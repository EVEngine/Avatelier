#pragma once
#include "desktop.hpp"
#include <Poco/Process.h>
#include <Poco/PipeStream.h>
#include <Poco/JSON/Parser.h>
#include <Poco/JSON/Stringifier.h>
#include <sstream>
#include <map>
#include <future>
#include <filesystem>
#include <iomanip>
#include <fstream>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

namespace studio_motion {
namespace fs = std::filesystem;
using Row = std::array<double,25>;
using Clip = std::vector<Row>;
using Keys = std::array<std::map<int,int>,25>;
inline const std::string header = "frame,root.x,root.y,root.z,pelvis.yaw,pelvis.pitch,pelvis.roll,spine.yaw,spine.pitch,spine.roll,neck.yaw,neck.pitch,lift.L,reach.L,elbow.L,abduct.L,hip.L,knee.L,ankle.L,lift.R,reach.R,elbow.R,abduct.R,hip.R,knee.R,ankle.R";

inline Clip read(const fs::path &file) {
    std::ifstream stream(file);
    std::string line;
    if (!std::getline(stream,line) || line != header) throw std::runtime_error("Expected Kimodo motion CSV");
    Clip rows;
    while (std::getline(stream,line)) {
        std::istringstream fields(line);
        int index;
        if (!(fields>>index) || index!=int(rows.size()) || index>=4948) throw std::runtime_error("Invalid frame");
        Row row{};
        for (double &v:row) {
            char comma;
            if (!(fields>>comma>>v) || comma!=',' || !std::isfinite(v) || std::abs(v)>1e6)
                throw std::runtime_error("Invalid channel");
        }
        if (!(fields>>std::ws).eof()) throw std::runtime_error("Extra channel");
        rows.push_back(row);
    }
    if (rows.size()<2) throw std::runtime_error("Empty clip");
    return rows;
}

// Only the background job accesses the worker. Keep it alive between prompts.
class Worker {
    Poco::Pipe input, output;
    std::unique_ptr<Poco::ProcessHandle> process;
    std::unique_ptr<Poco::PipeInputStream> reader;
    int id=0;
    using Object=Poco::JSON::Object;
    Object::Ptr rpc(std::string method,Object::Ptr params) {
        Object msg;
        msg.set("jsonrpc","2.0").set("method",method).set("params",params).set("id",++id);
        std::ostringstream out;
        msg.stringify(out);
        auto request=out.str()+"\n";
        if (input.writeBytes(request.data(),int(request.size()))!=int(request.size()))
            throw std::runtime_error("Worker pipe failed");
        std::string line;
        if (!std::getline(*reader,line)) throw std::runtime_error("Worker stopped");
        auto reply=Poco::JSON::Parser().parse(line).extract<Object::Ptr>();
        auto result=reply->getObject("result");
        if (!result || reply->getValue<int>("id")!=id || result->optValue<bool>("isError",false))
            throw std::runtime_error("Kimodo request failed");
        return result;
    }
public:
    explicit Worker(fs::path root) {
        auto exe=avatelier::desktop::worker(root/"km-engine","avatelier_kimodo");
        auto model=root.parent_path()/"data/kimodo";
        if(auto p=std::getenv("AVATELIER_KIMODO_EXE"))exe=p;
        if(auto p=std::getenv("AVATELIER_KIMODO_MODEL"))model=p;
        Poco::Process::Args args{"--mcp","--eve",model.string(),"--out",(root/"studio-motion").string()};
        if (auto device=std::getenv("AVATELIER_KIMODO_DEVICE"); device && *device)
            args.insert(args.end(), {"--device",device});
        process=std::make_unique<Poco::ProcessHandle>(Poco::Process::launch(exe.string(),args,&input,&output,nullptr));
        reader=std::make_unique<Poco::PipeInputStream>(output);
        Object::Ptr init=new Object;
        init->set("protocolVersion","2025-06-18");
        rpc("initialize",init);
        std::string ready="{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n";
        input.writeBytes(ready.data(),int(ready.size()));
    }
    ~Worker() { input.close(Poco::Pipe::CLOSE_WRITE); }
    Clip generate(const std::string &prompt,int frames,int steps,int seed) {
        Object::Ptr args=new Object, params=new Object;
        args->set("prompt",prompt).set("frames",frames).set("steps",steps).set("seed",seed);
        params->set("name","avatelier_kimodo_generate").set("arguments",args);
        auto data=rpc("tools/call",params)->getObject("structuredContent");
        if(!data) throw std::runtime_error("No motion");
        return read(avatelier::desktop::pathFromUtf8(data->getValue<std::string>("csv")));
    }
};

struct Editor {
    Clip base;
    Keys keys;
    std::vector<Keys> history;
    std::unique_ptr<avatelier::MotionRig> rig;
    std::unique_ptr<Worker> worker;
    std::future<Clip> job;
    int seed=42;
    fs::path lastExport;
    std::string prompt="A person walks forward.";
    std::mutex keyLock;
    std::vector<SDL_Keysym> pendingKeys;
    bool watching=false, typing=false, selectText=false;
    static int SDLCALL keyEvent(void *user,SDL_Event *event){
        if(event->type==SDL_KEYDOWN){
            auto &editor=*static_cast<Editor*>(user);
            std::lock_guard lock(editor.keyLock);
            if(editor.pendingKeys.size()<128 && (!event->key.repeat || event->key.keysym.sym!=SDLK_SPACE))
                editor.pendingKeys.push_back(event->key.keysym);
        }
        return 1;
    }
    void watch(bool active){
        if(active==watching)return;
        if(active)SDL_AddEventWatch(keyEvent,this);
        else SDL_DelEventWatch(keyEvent,this);
        watching=active;
        typing=false;
        std::lock_guard lock(keyLock);
        pendingKeys.clear();
    }
    ~Editor(){watch(false);}
    int nextKey(){
        SDL_Keysym key;
        {
            std::lock_guard lock(keyLock);
            if(pendingKeys.empty())return 0;
            key=pendingKeys.front();
            pendingKeys.erase(pendingKeys.begin());
        }
        auto code=key.sym;
        if(!typing){
            if(code==SDLK_SPACE)return 1;
            if(code==SDLK_LEFT)return 2;
            if(code==SDLK_RIGHT)return 3;
            return 0;
        }
        if(code==SDLK_RETURN||code==SDLK_KP_ENTER){typing=false;return 4;}
        if(key.mod&KMOD_CTRL){
            if(code==SDLK_a)selectText=true;
            if(code==SDLK_v)return 5;
            return 0;
        }
        if(code==SDLK_BACKSPACE||code==SDLK_DELETE){
            if(selectText)prompt.clear();
            else if(!prompt.empty()){
                auto i=prompt.size()-1;
                while(i>0 && (prompt[i]&0xc0)==0x80)--i;
                prompt.resize(i);
            }
        }else if(code>=32&&code<=126){
            if(selectText)prompt.clear();
            if((key.mod&KMOD_SHIFT)&&code>='a'&&code<='z')code-=32;
            if(prompt.size()<4096)prompt+=char(code);
        }else return 0;
        selectText=false;
        return 6;
    }
    void replace(Clip clip) {
        base=std::move(clip);
        keys={};
        history.clear();
    }
    void demo() {
        Clip rows(90);
        for(int i=0;i<90;i++){
            double phase=i*6.283185307/90, wave=std::sin(phase*3);
            auto& r=rows[i];
            r[6]=10*std::sin(phase);r[9]=-8*std::sin(phase);
            r[11]=65+14*wave;r[12]=14;r[13]=95+22*wave;
            r[18]=12;r[20]=12;r[14]=r[21]=5;
        }
        replace(std::move(rows));
    }
    void remember() {
        if(history.size()==64)history.erase(history.begin());
        history.push_back(keys);
    }
    double offset(int channel,int frame) const {
        const auto &track=keys.at(channel);
        auto right=track.lower_bound(frame);
        if(right!=track.end() && right->first==frame)return right->second;
        int a=0,b=int(base.size())-1;
        double x=0,y=0;
        if(right!=track.begin()){auto left=std::prev(right);a=left->first;x=left->second;}
        if(right!=track.end()){b=right->first;y=right->second;}
        return x+(y-x)*(frame-a)/(b-a);
    }
    Row sample(int frame) const {
        auto row=base.at(frame);
        for(int c=0;c<25;c++) row[c]+=offset(c,frame);
        return row;
    }
    avatelier::MotionResult preview(int frame) {
        if(!rig)rig=std::make_unique<avatelier::MotionRig>(avatelier::BodyRecipe{});
        auto row=sample(frame);
        avatelier::MotionRequest request;
        request.automatic=avatelier::AutoContact::off;
        request.previewShoulders=true;
        std::istringstream names(header);
        std::string key;
        std::getline(names,key,',');
        for(int i=0;i<25;i++){
            std::getline(names,key,',');
            if(i!=0 && i!=2)request.pose[key]=row[i]; // follow horizontal root motion
        }
        return rig->solve(request);
    }
    void save(fs::path root) {
        auto folder=root/"motions";
        fs::create_directories(folder);
        int n=1;
        fs::path file;
        do file=folder/("edit-"+std::to_string(n++)+".csv");while(fs::exists(file));
        std::ofstream out(file);
        out.exceptions(std::ios::failbit|std::ios::badbit);
        out<<header<<'\n'<<std::setprecision(12);
        for(int i=0;i<int(base.size());i++){
            out<<i;
            for(double v:sample(i))out<<','<<v;
            out<<'\n';
        }
        out.close();
        lastExport=file;
    }
    void latest(const fs::path& folder) {
        fs::path path;
        for(auto& entry:fs::directory_iterator(folder)){
            auto csv=entry.path()/"motion.csv";
            if(fs::is_regular_file(csv) && (path.empty()||fs::last_write_time(csv)>fs::last_write_time(path)))path=csv;
        }
        replace(read(path));
    }
    void start(fs::path root,int frames,int steps) {
        job=std::async(std::launch::async,[this,root,frames,steps,text=prompt,s=seed++]{
            try{
                if(!worker)worker=std::make_unique<Worker>(root);
                return worker->generate(text,frames,steps,s);
            }catch(...){worker.reset();throw;}
        });
    }
};
}
