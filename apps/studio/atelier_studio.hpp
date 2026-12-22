#pragma once
#include <Poco/JSON/Array.h>
#include <memory>
#include <atomic>
#include <future>
#include <chrono>
#include "common/Module.h"
#include "graphics/Graphics.h"
#include "graphics/Mesh.h"
#include <SDL2/SDL.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <simplesquirrel/simplesquirrel.hpp>
#include <vector>
#include <unordered_map>
#include "graphics/vulkan/Graphics.h"
#include "drape.hpp"
#include "paint.hpp"
#include "pose.hpp"
#include "studio_ik.hpp"
#include "fitted.hpp"
#include "outfit.hpp"
#include "skin_contact.hpp"
#include "gravity.hpp"
#include "hair.hpp"
#include "hair_shader.hpp"
#include "motion_editor.hpp"

namespace avatelier {
extern std::vector<std::string> studioArgs;
}

namespace eve {
using V = std::array<float, 3>;
using I = uint32_t;
struct Geometry {
  std::vector<V> p, n;
  std::vector<I> f;
};
struct Morph {
  std::vector<I> ids;
  std::vector<V> p, n;
};
struct Model {
  Geometry body, bones, muscles;
  bool hasHands=false;
  std::array<V,30> knuckles{};
  std::vector<I> fingerVertices;
  std::vector<StudioPose::J> fingerIds;
  std::vector<StudioPose::W> fingerWeights;
  std::vector<V> colors, regions;
  std::array<Morph, 21> morph;
  V head;
  void load(const std::filesystem::path &path) {
    std::ifstream stream(path, std::ios::binary);
    auto count = [&]() {
      I c = 0;
      if (!stream.read((char *)&c, 4) || c > 5000000)
        throw std::runtime_error("Invalid studio data");
      return c;
    };
    auto read = [&](auto &v, I n) {
      v.resize(n);
      if (!stream.read((char *)v.data(), n * sizeof(v[0])))
        throw std::runtime_error("Incomplete studio data");
    };
    auto geo = [&](Geometry &m) {
      I nv = count(), nf = count();
      read(m.p, nv);
      read(m.n, nv);
      read(m.f, nf);
      for (auto i : m.f)
        if (i >= nv)
          throw std::runtime_error("Invalid face");
    };
    char magic[4];
    if (!stream.read(magic, 4) || std::string_view(magic, 4) != "AVA2")
      throw std::runtime_error("Missing studio assets");
    geo(body);
    read(colors, body.p.size());
    read(regions, body.p.size());
    for (auto &m : morph) {
      I n = count();
      read(m.ids, n);
      read(m.p, n);
      read(m.n, n);
      for (auto i : m.ids)
        if (i >= body.p.size())
          throw std::runtime_error("Invalid morph");
    }
    geo(bones);
    geo(muscles);
    if (!stream.read((char *)head.data(), 12))
      throw std::runtime_error("Missing head");
    if(stream.read(magic,4)){
      if(std::string_view(magic,4)!="HND1" ||
         !stream.read(reinterpret_cast<char*>(knuckles.data()),sizeof(knuckles)))
         throw std::runtime_error("Invalid Studio hand section");
      auto n=count();
      read(fingerVertices,n);read(fingerIds,n);read(fingerWeights,n);
      for(I i=0;i<n;i++){
        if(fingerVertices[i]>=body.p.size())throw std::runtime_error("Invalid finger vertex");
        for(auto j:fingerIds[i])if(j>=47)throw std::runtime_error("Invalid finger weight");
      }
      hasHands=true;
    }
  }
};
inline float sat(float x) { return std::clamp(x, 0.f, 1.f); }
inline float ramp(float x) {
  x = sat(x);
  return x * x * (3 - 2 * x);
}
inline float band(float y, float c, float w) {
  return std::exp(-std::pow((y - c) / w, 2.f));
}
inline V tint(V c, float w) {
  for (float &x : c)
    x *= w;
  return c;
}
inline constexpr V tones[] = {
    {.86, .57, .43}, {.64, .35, .22}, {.38, .175, .097}, {.15, .062, .039}};
inline constexpr V hairs[] = {{.032, .021, .019},
                       {.14, .056, .023},
                       {.52, .30, .117},
                       {.48, .49, .53},
                       {.21, .044, .026}};
inline constexpr V fabrics[] = {{.026, .20, .215},  {.055, .089, .18},
                         {.44, .065, .057},  {.63, .54, .398},
                         {.045, .046, .054}, {.38, .45, .58}};
#include "drag_preview.hpp"
class AtelierStudio : public Module {
public:
  Module_REG(AtelierStudio);
  using Mesh = graphics::Mesh;
  using Values=std::array<int,31>;
  graphics::Graphics *gfx = nullptr;
  std::filesystem::path root;
  StudioHair library;
  graphics::Shader *fiberShader=nullptr;
  Mesh *fiberMesh=nullptr, *previousFiberMesh=nullptr;
  glm::vec3 hairCenter{};
  std::array<int,13> fiberKey{};
  bool fiberActive=false;
  bool fiberVisible() { return fiberActive && fiberMesh && ik.hand<0; }
  graphics::Shader *hairShader() { return fiberShader; }
  Mesh *hairMesh() {
    const auto hairTransform=pose.palette[4]*drag.hair;
    if(fiberMesh && !fiberMesh->setSkinPalette(glm::value_ptr(hairTransform),1))
      throw std::runtime_error("Hair palette upload failed");
    const auto& head=hairTransform;
    auto center=head*glm::vec4(hairCenter,1.f);
    fiberShader->sendVec3("center",center.x,center.y,center.z);
    fiberShader->sendVec3("up",head[1].x,head[1].y,head[1].z);
    return fiberMesh;
  }
  bool useFibers() {
    if (std::getenv("AVATELIER_FLAT_HAIR")) return false;
    if (!fiberShader) {
      fiberShader=gfx->newMeshShader(studioHairFragment);
      if(!fiberShader)return false;
      graphics::hair::bindDefaults(fiberShader);
      fiberShader->declareVec3("pigment");
      fiberShader->declareVec3("center");
      fiberShader->declareVec3("up");
      fiberShader->sendFloat("specExp",112.f);
      fiberShader->sendFloat("marschnerTRT",.55f);
      fiberShader->sendFloat("rootAoStrength",.42f);
    }
    auto c=hairs[val[23]];
    fiberShader->sendVec3("pigment",c[0],c[1],c[2]);
    return true;
  }
  bool hairReady(int id) { return library.load(id); }
  int hairLatest() { return library.latest(); }
  int hairGenerate()
  {
      return library.generate();
  }
  int hairPoll()
  {
      return library.poll();
  }
  Model models[2];
  StudioPose pose;
  StudioIK ik;
  studio_motion::Editor editor;
  bool editingMotion=false;
  int lastMotionFrame=-1;
  std::string motionTitle(){
    std::string s=editor.prompt;
    for(auto& c:s)if(c<32||c>126)c=' ';
    if(s.size()>28)s=editor.typing?s.substr(s.size()-28):s.substr(0,25)+"...";
    return s;
  }
  int motion(int op,int a,int b){
    namespace fs=std::filesystem;
    auto& e=editor;
    try{
      const auto build=fs::absolute(root).parent_path();
      switch(op){
        case 0:
          if(e.base.empty())e.demo();
          e.watch(true);
          editingMotion=true;
          lastMotionFrame=-1;
          return int(e.base.size());
        case 1:
          ik.result=e.preview(a);
          if(lastMotionFrame<0 || std::abs(a-lastMotionFrame)>1){
            skinContact.cut();
            gravity.invalidate();
          }
          lastMotionFrame=a;
          ik.contactPending=ik.constrained=false;
          updateIK();
          return 1;
        case 2: return int(std::round(e.offset(a,b)));
        case 3: return e.keys.at(a).contains(b);
        case 4: e.remember();return 1;
        case 5: e.keys.at(a)[b/1000]=b%1000-180;return 1;
        case 6: e.remember();e.keys.at(a).erase(b);return 1;
        case 7:
          if(e.history.empty())return 0;
          e.keys=std::move(e.history.back());e.history.pop_back();return 1;
        case 8: {
          e.save(root);
          auto path=e.lastExport.u8string();
          if(!test && SDL_SetClipboardText(reinterpret_cast<const char*>(path.c_str()))!=0)return 2;
          return 1;
        }
        case 9: e.latest(build/"mcp-results");return int(e.base.size());
        case 10:
          if(e.job.valid()||e.prompt.find_first_not_of(" \t\r\n")==std::string::npos)return 0;
          e.start(build,a,b);return 1;
        case 11:
          if(!e.job.valid()||e.job.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return 0;
          e.replace(e.job.get());return int(e.base.size());
        case 12: {
          static const std::array<std::string,4> prompts={"A person walks forward.","A person runs forward.","A person waves hello.","A person jumps up."};
          e.prompt=prompts.at(a);return 1;
        }
        case 13: case 14: {
          auto* raw=SDL_GetClipboardText();
          std::string value=raw?raw:"";
          SDL_free(raw);
          if(value.empty()||value.size()>4096)return -1;
          if(op==13){e.prompt=value;e.selectText=false;return 1;}
          if(value.size()>2&&value.front()=='"'&&value.back()=='"')value=value.substr(1,value.size()-2);
          auto path=fs::u8path(value);
          if(path.extension()!=".csv"||!fs::is_regular_file(path))return -1;
          e.replace(studio_motion::read(path));return int(e.base.size());
        }
        case 15: e.watch(false);editingMotion=false;skinContact.cut();gravity.invalidate();ik.solve(true);updateIK();return 1;
        // Operations 22-25 bridge the Studio inbox to the UI thread.
        case 22: {
          if(gravity.pending.empty() || !gravity.response.empty())return 0;
          const auto &cmd=gravity.command;
          if(cmd=="get_character"){
            Poco::JSON::Object character;
            character.set("female",pose.female).set("heightCm",val[1]);
            Poco::JSON::Array::Ptr matrices=new Poco::JSON::Array;
            for(auto &matrix:pose.palette){
              Poco::JSON::Array::Ptr values=new Poco::JSON::Array;
              for(int i=0;i<16;++i)values->add(glm::value_ptr(matrix)[i]);
              matrices->add(values);
            }
            character.set("skinMatricesColumnMajor",matrices);
            std::ostringstream out;
            character.stringify(out);
            gravity.response=out.str();
            return 0;
          }
          if(cmd=="capture_viewport" || cmd=="export_motion"){
            gravity.response="error Studio file operation failed";
            fs::path file;
            if(cmd=="capture_viewport"){
              file=fs::absolute(root/("viewport-"+gravity.pending+".png"));
              if(!gfx->saveFramePng(file.string()))return 0;
            }else{
              if(!editingMotion){gravity.response="error Open the motion tab first";return 0;}
              e.save(root);
              file=fs::absolute(e.lastExport);
            }
            Poco::JSON::Object result;
            auto path=file.u8string();
            result.set(cmd=="export_motion"?"csv":"png",std::string(path.begin(),path.end()));
            std::ostringstream out;
            result.stringify(out);
            gravity.response=out.str();
            return cmd=="export_motion"?7:0;
          }
          if(cmd=="load"){
            if(a){gravity.response="error Export edits and finish generation before loading";return 0;}
            gravity.response="error Cannot read Kimodo clip";
            auto dir=fs::absolute(root).lexically_normal();
            if(dir.filename().empty())dir=dir.parent_path();
            auto clip=dir.parent_path()/"mcp-results"/("kimodo-"+std::to_string(gravity.argument));
            if(fs::is_symlink(clip)||fs::is_symlink(clip/"motion.csv")||!fs::is_regular_file(clip/"motion.npz"))return 0;
            e.replace(studio_motion::read(clip/"motion.csv"));
            gravity.response.clear();
            return 1;
          }
          const std::array<std::string,5> actions={"play","pause","seek","loop_on","loop_off"};
          for(int i=0;i<5;++i)if(cmd==actions[i]){
            if(!editingMotion || (cmd=="seek" && (gravity.argument<0 || gravity.argument>=int(e.base.size())))){
              gravity.response="error Open motion tab and use a valid frame";
              return 0;
            }
            return i+2;
          }
          return 0;
        }
        case 23: return gravity.argument;
        case 24: return int(e.base.size());
        case 25: {
          Poco::JSON::Object state;
          state.set("frames",int(e.base.size())).set("frame",a).set("playing",bool(b&1)).set("loop",bool(b&2));
          std::ostringstream out;
          state.stringify(out);
          gravity.response=out.str();
          return 1;
        }
        case 20: e.typing=e.selectText=a!=0;return 1;
        case 21: return e.nextKey();
        case 16: return int(std::round(e.base.at(b).at(a)+e.offset(a,b)));
        case 17: return std::getenv("AVATELIER_MOTION_TEST")?std::atoi(std::getenv("AVATELIER_MOTION_TEST")):0;
        case 18: return int(e.keys.at(a).size());
        case 19: {
          auto& track=e.keys.at(a);auto it=track.lower_bound(b);
          return it==track.end()?-1:it->first;
        }
      }
    }catch(const std::exception& err){std::cerr<<"Studio motion: "<<err.what()<<std::endl;}
    return -1;
  }
  StudioContact skinContact;
  StudioGravity gravity;
  static int launchWord(const char *name){
    int found=0;
    for(unsigned i=0;i<avatelier::studioArgs.size();++i)
      if(avatelier::studioArgs[i]==name)found=int(i)+1;
    return found;
  }
  const int detailedTissue=[]{
    int mode=0, at=0;
    auto take=[&](const char *name, int value){
      int i=launchWord(name);
      if(i>at){at=i;mode=value;}
    };
    take("preview", 2);
    take("anatomy", 1);
    return mode;
  }();
  bool gravityEnabled(){return gravity.enabled;}
  void toggleGravity(){gravity.toggle();skinContact.unchanged=0;}
  bool pollGravity(){
    bool select=gravity.poll(root);
    if(!gravity.pending.empty())skinContact.unchanged=0;
    return select;
  }
  void gravityReply(){
    gravity.reply(root,pose.female,skinContact.deformed && displayMesh()==contactMesh && !skinContact.source.empty(),skinContact.gravityPeakMm);
  }
  Mesh *contactMesh = nullptr;
  DragPreview drag;
  int auditUI(){auto mode=std::getenv("AVATELIER_UI_TEST");return mode?std::atoi(mode):0;}
  int buildCount(){return drag.commits;}
  int micros(){return int((SDL_GetPerformanceCounter()*1000000ULL/SDL_GetPerformanceFrequency())%1000000000ULL);}
  void previewValue(int id,int value){
    if(id<0){drag.field=-1;drag.hair=glm::mat4(1);return;}
    if(id<1||id>=30||!current||ik.hand>=0||(id==9&&value<=0))return;
    drag.update(gfx,pose,models[displayed[0]!=0],displayed,id,value);
  }
  Mesh *displayMesh()
  {
      if(drag.field>=0)return drag.mesh;
      return ik.hand < 0 && skinContact.deformed ? contactMesh : viewMesh();
  }
  int skinMode = 2;
  bool skinDebug = false;
  void skinOptions(int mode, bool debug)
  {
      if (mode != skinMode && ik.active && current)
      {
          ik.solve(true);
          updateIK();
      }
      skinMode = std::clamp(mode, 0, 3);
      skinDebug = debug;
      skinContact.unchanged = 0;
  }
  // The runtime owns pose acceptance and the IK retry transaction.
  int pressStep = -1;
  void pressAbdomen(int step)
  {
      ik.pins.clear();
      ik.angles.clear();
      auto reference = ik.rig->solveLocked({}, {{"reach.L", 10. - step * 3.}, {"twist.L", 78.}, {"elbow.L", 105.}}, 18);
      auto &bind = ik.rig->controls();
      ik.pins["pelvis"] = bind.at("pelvis");
      ik.pins["elbow.L"] = reference.frames.at("shoulder.L").apply(bind.at("elbow.L"));
      ik.pins["wrist.L"] = reference.frames.at("wrist.L").apply(bind.at("wrist.L"));
      ik.solve(true);
      updateIK();
      if (test && std::getenv("AVATELIER_CONTACT_TEST"))
          std::ofstream(root / "pins.txt", std::ios::app)
              << 56 + step << " reachable " << ik.result.target_error_mm << "\n";
  }
  int contactFrame(float dt)
  {
      if (!current || skinContact.source.empty() || ik.hand >= 0)
          return 0;
      if (pressStep >= 0 && ik.active)
      {
          pressAbdomen(pressStep);
          if (++pressStep > 6)
              pressStep = -1;
      }
      auto start = SDL_GetPerformanceCounter();
      auto layers=[&](float seconds){
          auto field=gravity.advance(skinContact,pose,ik,seconds,detailedTissue && !editingMotion && skinMode,
                                     detailedTissue == 2);
          if(test && !gravity.muscles.combined.empty())
              std::ofstream(root/"anatomy.log",std::ios::app)<<gravity.muscles.contacts<<" "<<gravity.muscles.peakMm<<"\n";
          return field;
      };
      if(skinDebug)skinContact.uv=skinContact.tex;
      if(!skinContact.step(pose,ik,[&]{updateIK();},models[displayed[0]!=0].hasHands,dt,skinMode,layers,skinDebug,
          [&](int i){skinContact.uv[i]={.75f,5.5f/6.f};}))
          return skinContact.count;
      auto solved = SDL_GetPerformanceCounter();
      if(!skinDebug)skinContact.uv=skinContact.tex;
      skinContact.upload(gfx, contactMesh);
      if (test && std::getenv("AVATELIER_CONTACT_TEST"))
      {
          double ms = 1000. / SDL_GetPerformanceFrequency();
          std::ofstream(root / "contact.tsv", std::ios::app)
              << skinMode << " " << skinContact.count << " " << skinContact.peak << " " << skinContact.armBody << " "
              << skinContact.armFold << " " << skinContact.legPair << " " << skinContact.handBody << " "
              << (solved - start) * ms << " " << (SDL_GetPerformanceCounter() - solved) * ms << " "
              << skinContact.rawDepth << " " << skinContact.residual << " " << skinContact.swept << " "
              << skinContact.maxShift << " " << skinContact.fraction << " " << (skinMode ? skinContact.meshResidual : 0)
              << " " << skinContact.beforeIK << " " << skinContact.afterIK << " " << (ik.active ? ik.pinError(5) : -1)
              << " " << skinContact.palms << " " << skinContact.phalanges << " " << skinContact.displaced*1e6f
              << " " << skinContact.returned*1e6f << " " << skinContact.bulge*1000 << "\n";
      }
      return skinContact.count;
  }
  void flexElbows(float radians)
  {
      pose.elbow = std::clamp(radians, 0.f, 2.66f);
  }
  int skinTest(int frame)
  {
      if (!test || !std::getenv("AVATELIER_CONTACT_TEST"))
          return -1;
      if (frame >= 0)
      {
          if (ik.active)
          {
              if (frame >= 41 && frame <= 52)
              {
                  ik.pins.clear();
                  ik.angles.clear();
                  if (frame < 52)
                  {
                      for (int axis = 0; axis < 6; axis++)
                          ik.angles[axis] = 0;
                      ik.pins["pelvis"] = ik.rig->controls().at("pelvis");
                      ik.pins["elbow.L"] = {275, 1160, 155};
                      ik.pins["wrist.L"] = {55, 1100, 155. - (frame - 41) * 24};
                  }
                  else
                  {
                      ik.pins["knee.L"] = {35, 470, 30};
                      ik.pins["knee.R"] = {-35, 470, 30};
                  }
                  ik.solve(true);
                  updateIK();
                  std::ofstream log(root / "pins.txt", std::ios::app);
                  log << frame << " max " << ik.result.target_error_mm;
                  for (int i = 0; i < 15; i++)
                      if (ik.pins.contains(StudioIK::names[i]))
                          log << " " << StudioIK::names[i] << " " << ik.pinError(i);
                  log << "\n";
              }
          }
          flexElbows((frame - 5) * .14f);
          animate(0, 0, 0);
      }
      return int(skinContact.peak * 1000000);
  }
  // A compact view of the same skinned vertices. Excluding unrelated triangles
  // allows a full orbit around the palm even when it rests against the torso.
  std::array<Mesh*,2> hands{}, oldHands{};
  Mesh *viewMesh(){return ik.hand<0?current:hands.at(ik.hand);}
  struct HandCut {
    Geometry geometry;
    std::vector<DragPreview::UV> tex;
    StudioPose rig{};
  };
  static void sliceHands(const Model& model,const Geometry& g,const std::vector<DragPreview::UV>& uv,
                         const StudioPose& pose,std::array<HandCut,2>& cuts){
    for(int side=0;side<2;side++){
      auto& cut=cuts[side].geometry;
      auto& tex=cuts[side].tex;
      auto& joints=cuts[side].rig.ids;
      auto& weights=cuts[side].rig.weights;
      std::vector<int> remap(model.body.p.size(),-1);
      for(size_t i=0;i<remap.size();i++){
        auto p=model.body.p[i];
        if((side?-p[0]:p[0])<.334f||p[1]>1.196f||model.regions[i][0]<.5f)continue;
        remap[i]=int(cut.p.size());
        cut.p.push_back(g.p[i]);cut.n.push_back(g.n[i]);tex.push_back(uv[i]);
        joints.push_back(pose.ids[i]);weights.push_back(pose.weights[i]);
      }
      auto &indices=model.body.f;
      for(size_t i=0;i+2<indices.size();i+=3){
        int a=remap[indices[i]],b=remap[indices[i+1]],c=remap[indices[i+2]];
        if(a>=0&&b>=0&&c>=0)cut.f.insert(cut.f.end(),{I(a),I(b),I(c)});
      }
      if(cut.f.empty())throw std::runtime_error("Empty Studio hand");
    }
  }
  void uploadHands(std::array<HandCut,2>& cuts){
    for(int side=0;side<2;side++){
      auto& cut=cuts[side];
      oldHands[side]=uploadBody(oldHands[side],cut.geometry,cut.tex,cut.rig,nullptr);
    }
  }
  void updateIK(){
    if(ik.active && current)
      ik.skin(pose,models[val[0]!=0],viewMesh(),[&](V p,float a,float l){return deform(p,a,l);});
  }
  int handMode(int side){
    pressStep=-1;
    if(!ik.active||side< -1||side>1)return -1;
    ik.hand=side>=0&&models[val[0]!=0].hasHands && val[30]==0 ? side:-1;
    updateIK();
    return ik.hand;
  }
  float handCamera(int i,float turn){
    auto view=ik.handView(turn);
    if(i<0||i>=9)return 0;
    return (i<3?view.eye:i<6?view.target:view.vertical)[i%3];
  }
  int ikPick(int x,int y,float turn){return ik.pick(x,y,turn,pose.height);}
  int axisInfo(int id,int what){
    auto [lo,hi]=ik.limits(id);
    if(what==0)return int(lo);
    if(what==1)return int(hi);
    if(what==2)return int(std::round(ik.value(id)));
    return ik.angles.contains(id);
  }
  void setAxis(int id,int value,int phase){
    pressStep=-1;
    auto [lo,hi]=ik.limits(id);
    if(lo==hi||!ik.active)return;
    if(phase==0||phase==3)ik.remember();
    if(phase==3)ik.angles.erase(id);
    else ik.angles[id]=std::clamp(double(value),lo,hi);
    if(id<45)ik.solve(phase>=2);
    updateIK();
  }
  int ikState(int i){
    if(i==-7)return std::getenv("AVATELIER_HAND_TEST")!=nullptr;
    if(i>=15&&i<45)return ik.angles.contains(i*3)||ik.angles.contains(i*3+1);
    if(i==-1)return ik.active;
    if(i==-2)return ik.gpu;
    if(i==-3)return int(ik.result.target_error_mm+.5);
    if(i==-8)return ik.worstPin();
    if(i==-10)return ik.constrained?2:skinContact.fraction<.999f;
    if(i==-9)return int(skinContact.maxShift*1000+.5);
    if(i==-5)return launchWord("autopose")||detailedTissue;
    if(i==-6)return std::getenv("AVATELIER_IK_BENCH")!=nullptr;
    if(i==-4)return std::getenv("AVATELIER_IK_TEST")!=nullptr;
    return i>=0 && i<15 && ik.pins.contains(StudioIK::names[i]);
  }
  int ikPixel(int i,int axis,float turn){
    if(i<0||i>=45||axis<0||axis>1)return -1;
    return int(std::round(ik.screen(i,turn,pose.height)[axis]));
  }
  bool positionMoved=false;
  int ikAction(int action,int x,int y,float turn){
    pressStep=-1;
    if(action==8 && ik.active && ik.hand<0){
      ik.remember();
      pressStep=0;
      return 1;
    }
    if(action==0){
      if(!ik.active)ik.init();
      ik.active=!ik.active;ik.hand=-1;
      ik.selected=-1;
      return ik.active;
    }
    if(!ik.active)return -1;
    if(action==7&&x>=0&&x<15){
      auto key=StudioIK::names[x];
      ik.remember();
      if(!ik.pins.erase(key))ik.pins[key]=ik.result.skeleton.at(key).world_mm;
      ik.solve(true);updateIK();
      return x;
    }
    if(action==1||action==4){
      int i=ik.pick(x,y,turn,pose.height);
      if(i<0||i>=15)return -1;
      auto k=StudioIK::names[i];
      if(action==4){
        if(ik.pins.contains(k)){
          ik.remember();ik.pins.erase(k);ik.solve(true);updateIK();
        }
        return i;
      }
      positionMoved=false;
      ik.selected=i;ik.startX=x;ik.startY=y;
      ik.depth=ik.screen(i,turn,pose.height).z;
      ik.origin=ik.result.skeleton.at(k).world_mm;
      return i;
    }
    if(action==2||action==3){
      int i=ik.selected;
      if(i<0)return -1;
      if(!positionMoved){
        if(std::hypot(x-ik.startX,y-ik.startY)<3){
          if(action==3)ik.selected=-1;
          return i;
        }
        ik.remember();positionMoved=true;
      }
      double scale=1000.*ik.depth/(1644.6*pose.height);
      double dx=(x-ik.startX)*scale;
      auto p=ik.origin;
      p.x+=dx*std::cos(turn);p.z-=dx*std::sin(turn);
      p.y-=(y-ik.startY)*scale;
      ik.pins[StudioIK::names[i]]=p;
      ik.solve(action==3);
      if(action==3)ik.selected=-1;
    }else if(action==5){
      if(ik.history.empty())return -1;
      ik.pins=ik.history.back().pins;ik.angles=ik.history.back().angles;ik.history.pop_back();ik.solve(true);
    }else if(action==6){
      ik.remember();ik.pins.clear();ik.angles.clear();ik.solve(true);
    }
    updateIK();
    return 1;
  }

  graphics::Texture *pigments=nullptr;
  graphics::Texture *poseTexture(){return pigments;}
  // The deferred skin pass samples MainTex, not the static vertex color stream.
  // Each material has a separate two-axis ramp for its pigments and trim.
  std::vector<std::array<float,2>> makePalette(const Values& val,bool upload,const std::vector<std::array<float,4>>& colors,size_t clothes,size_t top,size_t hair){
    constexpr int N=128,rows=6;

    auto primary=tones[val[10]];
    auto trim=val[26]==3?V{.44f,.39f,.33f}:fabrics[val[28]];
    if(upload){
    std::vector<uint8_t> pixels(N*N*rows*4,255);
    for(int y=0;y<N*rows;y++)for(int x=0;x<N;x++){
      float a=x/float(N-1),b=(y%N)/float(N-1);
      V c;
      switch(y/N){
      case 0:c={primary[0]*a,primary[1]*b,primary[2]*b};break;
      case 1:c={a,b,val[0]?b*.86f:b*.90f};break;
      case 2:c=tint(fabrics[val[28]],a);break;
      case 3:c=tint(fabrics[val[27]],a);
        for(int k=0;k<3;k++)c[k]+=trim[k]*b;
        break;
      case 4:c=tint(hairs[val[23]],a*1.2f);break;
      default:c=val[30]==1?V{.92f,.79f,.61f}:V{.52f,.082f,.055f};
      }
      for(int k=0;k<3;k++)pixels[(y*N+x)*4+k]=uint8_t(sat(c[k])*255+.5f);
    }
    if(!pigments)pigments=gfx->newTexture(N,N*rows,pixels.data(),false,false);
    else if(!gfx->updateTexture(pigments,N,N*rows,pixels.data()))throw std::runtime_error("Pose texture refresh failed");
    if(!pigments)throw std::runtime_error("Pose texture creation failed");
    }
    std::vector<std::array<float,2>> uv;
    uv.reserve(colors.size());
    for(size_t i=0;i<colors.size();i++){
      const auto& c=colors[i];int row=0;float a=0,b=0;
      if(val[30])row=5;
      else if(i>=hair){row=4;a=c[0]/(hairs[val[23]][0]*1.2f);}
      else if(i>=top){
        row=3;auto cloth=fabrics[val[27]];
        bool stripe=c[0]==trim[0]&&c[1]==trim[1]&&c[2]==trim[2];
        if(stripe)b=1;else a=c[0]/cloth[0];
      }else if(i>=clothes){row=2;a=c[0]/fabrics[val[28]][0];}
      else if(models[val[0]].regions[i][2]){row=1;a=c[0];b=c[1];}
      else {a=c[0]/primary[0];b=c[1]/primary[1];}
      uv.push_back({(.5f+sat(a)*(N-1))/N,(row*N+.5f+sat(b)*(N-1))/(N*rows)});
    }
    return uv;
  }
  void animate(float open,float effort,float belly){
    if(ik.active)return;
    pose.apply(current,open,effort,belly);
  }
  void poseOptions(int style,int enabled){pose.preset=style;pose.breathing=enabled;}
  int readPose(){return pose.preset+4*pose.breathing;}
  std::array<int, 31> val{};
  Mesh *current = nullptr;
  bool test = false;
  GarmentPaint canvas;
  FittedCloth cloth;
  Outfit outfit;
  Mesh *dressUp(int id){
    if(!fitting||id<1||id>3)return nullptr;
    outfit.update(gfx,cloth,pose,id,.016f);
    return outfit.mesh;
  }
  graphics::Texture *trimPalette(){return outfit.palette;}
  void clearOutfit(){outfit.kind=0;}
  bool fitting=false;
  std::vector<glm::vec3> auditBody;
  std::unique_ptr<avatelier::StudioDrape> sim;
  std::vector<V> restP, restN;
  std::array<GarmentPaint, 5> boards;
  int activePattern = -1;
  float elapsed = 0, opening = 2;
  Mesh *paintMesh();
  int solverFrame();
  void shutdownDrape();
  void advanceDrape();
  static void rasterBoard(GarmentPaint &canvas, const avatelier::StudioDrape &drape);
  void prepareBoard(int id, GarmentPaint &canvas, avatelier::StudioDrape &drape);
  Mesh *solvePattern(int id);
  avatelier::RenderDevice renderDevice();
  Mesh *showPattern(int id);
  Mesh *wear(bool enabled){
    shutdownDrape();
    outfit.kind=0;
    fitting=enabled;
    pose.sideBend=pose.forwardBend=pose.elbow=0;
    return build();
  }
  Mesh *wornMesh(){return cloth.mesh;}
  void simulate(float side,float forward,float lift,float elbow,float dt){
    if(sim){
      // Only the deterministic snapshot runner requests a fixed step count.
      const bool interactive=!test||input(82)==0;
      if(interactive&&!sim->ready())return;
      elapsed+=std::clamp(dt,0.f,.1f);
      while(elapsed>=1.f/30){
        elapsed-=1.f/30;
        if(sim->frame>=270){
          opening+=std::clamp(lift-opening,-.024f,.024f);
          pose.elbow+=std::clamp(elbow-pose.elbow,-.025f,.025f);
          pose.forwardBend+=std::clamp(forward-pose.forwardBend,-.012f,.012f);
        }
        advanceDrape();
        if(interactive){elapsed=std::min(elapsed,1.f/30);break;}
      }
      return;
    }
    pose.sideBend=side;pose.forwardBend=forward;pose.elbow=elbow;
    animate(lift,0,0);
    contactFrame(dt);
    cloth.step(gfx,pose,canvas.fabric.style,dt,skinContact);
    if(outfit.kind)outfit.update(gfx,cloth,pose,outfit.kind,dt);
  }
  void snapshot(int id){
    if(test&&sim){
      std::vector<V> points;
      sim->read(points);
      cloth.pos.clear();
      for(auto &p:points)cloth.pos.push_back(FittedCloth::point(p));
      cloth.faces=sim->indices;
    }
    if(test&&fitting)cloth.dump(root/("fit"+std::to_string(id)+".bin"),models[val[0]!=0],pose,auditBody,skinContact,outfit.kind?&outfit.p:nullptr,outfit.kind?&outfit.indices:nullptr);
  }
  Mesh *garment() {
    return canvas.open(gfx, root, test) ? canvas.mesh : nullptr;
  }
  bool bend(float side,float forward){
    if(!canvas.folds.update(gfx,canvas.mesh,canvas.corners,TrunkMotion(side,forward),
       canvas.fabric.style,side==0&&forward==0))return false;
    pose.sideBend=side;
    pose.forwardBend=forward;
    animate(float(pose.preset),0,0);
    return true;
  }
  bool setFabric(int mode) { return canvas.setFabric(mode); }
  bool exportFabric(float roughness) { return canvas.exportFabric(roughness); }
  graphics::Texture *atlas(int layer) {
    if (layer == 3) return canvas.surface;
    if (layer == 4) return canvas.normalMap;
    return layer == 2   ? canvas.wire
           : layer == 1 ? canvas.overlay
                        : canvas.texture;
  }
  bool hasTips() { return canvas.tipsLoaded; }
  void brush(int id, int value) {
    int *fields[] = {&canvas.diameter,        &canvas.hardness,
                     &canvas.opacity,         &canvas.flow,
                     &canvas.spacing,         &canvas.rgb,
                     &canvas.dynamics.tip,    &canvas.dynamics.speed,
                     &canvas.dynamics.fade,   &canvas.dynamics.scatter,
                     &canvas.dynamics.jitter, &canvas.dynamics.rotation};
    if (id >= 0 && id < int(std::size(fields)))
      *fields[id] = value;
  }
  void stroke(graphics::Camera3D *cam, int x, int y, bool start) {
    if(sim&&start&&x<700){
      std::vector<V> points;
      sim->read(points);
      for(size_t i=0;i<canvas.corners.size();i++)
        canvas.corners[i].p=FittedCloth::point(points[sim->indices[i]]);
    }
    if(!sim&&fitting && x<700){
      glm::vec2 uv;
      if(!cloth.pick(cam,float(x),float(y),uv)){
        canvas.active=false;
        if(start)canvas.stroke(cam,700,105,true);
        return;
      }
      x=700+int(uv.x*630);y=105+int(uv.y*630);
    }
    canvas.stroke(cam, x, y, start);
  }
  void flush() { canvas.flush(); }
  bool paintFile(bool save) { return canvas.file(save); }
  void history(bool redo) { canvas.history(redo); }
  int init() {
    gfx = graphics::Graphics::create();
    root =
        std::getenv("AVATELIER_STUDIO") ? std::getenv("AVATELIER_STUDIO") : ".";
    models[0].load(root / "male.bin");
    library.root=std::filesystem::absolute(root);
    models[1].load(root / "female.bin");
    test = std::getenv("AVATELIER_TEST") != nullptr;
    if (test)
      gfx->setScreenReadbackEnabled(true);
    if(test && std::getenv("AVATELIER_CONTACT_TEST")){
      // Both endpoints are 100 mm away, outside the 36 mm search radius.
      StudioPose rig;
      StudioContact trial;
      rig.ids={{0,0,0,0},{7,0,0,0}};
      rig.weights={{1,0,0,0},{1,0,0,0}};
      std::fill_n(rig.palette,47,glm::mat4(1));
      trial.nodes={{0,0,{0,0,0},{0,0,1}},{1,1,{0,0,.1f},{0,0,-1}}};
      trial.detect(rig,1);
      trial.history=true;
      rig.palette[7][3].z=-.20f;
      if(trial.detect(rig,1)[1].other!=0 || trial.swept!=1 ||
         std::abs(trial.advance[1]-.565f)>.001f || trial.advance[3]!=1)
        throw std::runtime_error("Swept contact failed");
      rig.palette[7][3].z=0;
      if(trial.detect(rig,1)[1].other>=0 || trial.fraction!=1)
        throw std::runtime_error("Contact failed to release");
      std::ofstream(root/"pins.txt",std::ios::trunc);
      std::ofstream(root/"contact.tsv")<<"mode pairs peak armBody elbow legs handBody solveMs uploadMs rawDepth residual swept shift fraction meshResidual beforeIK afterIK wristError palms phalanges displacedMl returnedMl bulgeMm\n";
    }
    return test;
  }
  int input(int which) {
    if(which==82)return test&&std::getenv("AVATELIER_DRAPE_TEST")?std::atoi(std::getenv("AVATELIER_DRAPE_TEST")):0;
    if(which==81)return test && std::getenv("AVATELIER_OUTFIT_TEST");
    if(which==7)return test && std::getenv("AVATELIER_HAIR_TEST");
    if (which == 5) return std::getenv("AVATELIER_POSE_TEST") != nullptr;
    if (which == 4) return std::getenv("AVATELIER_PAINT_TEST") != nullptr;
    int x, y;
    int mask = SDL_GetMouseState(&x, &y);
    if(which==6)return mask & SDL_BUTTON_RMASK;
    return which == 0   ? x
           : which == 1 ? y
           : which == 2 ? (mask & 1)
                        : SDL_GetKeyboardState(nullptr)[SDL_SCANCODE_ESCAPE];
  }
  void set(int i, int v) { val.at(i) = v; }
  int get(int i) { return val.at(i); }
  bool recipe(bool write) {
    pressStep=-1;
    auto path = root / (test ? "test-character.txt" : "character.txt");
    if (write) {
      std::ofstream out(path);
      out << "AVA2\n";
      for (int x : val)
        out << x << ' ';
      out<<'\n'<<pose.preset<<' '<<pose.breathing<<'\n';
      ik.save(out);
      return bool(out.flush());
    }
    std::ifstream in(path);
    std::string tag;
    in >> tag;
    if (tag != "AVA2")
      return false;
    auto next = val;
    for (auto &x : next)
      if (!(in >> x))
        return false;
    int style=0,enabled=1;
    if(!(in>>style>>enabled)){style=0;enabled=1;}
    if(!ik.read(in))return false;
    poseOptions(std::clamp(style,0,2),enabled!=0);
    val = next;
    return true;
  }
  bool capture(int index) {
    return gfx->saveFramePng(
        (root / ("review" + std::to_string(index) + ".png")).string());
  }
  V deform(V p,float arm,float leg){return shape(val,p,arm,leg);}
  static V shape(const Values& val,V p, float arm, float leg) {
    auto [x, y, z] = p;
    float head = ramp((y - 1.46f) / .09f), side = x >= 0 ? 1.f : -1.f;
    float h = val[1] / 175.f, scale = 7.5f / (val[9] * .1f),
          mass = val[2] * .01f;
    float shoulder = val[3] * .0018f, reach = val[7] * .0015f;
    float width = mass * .17f + band(y, 1.32f, .115f) * val[4] * .0017f +
                  band(y, 1.106f, .10f) * val[5] * .002f +
                  band(y, .932f, .104f) * val[6] * .0017f;
    float trunk = (1 - head) * (1 - arm);
    float shift = val[8] * .00075f *
                  (ramp((y - .07f) / .85f) * (1 - ramp((y - .94f) / .56f)));
    p[0] = x * (1 +
                trunk * (width * (1 - .72f * leg) +
                         shoulder * band(y, 1.41f, .095f)) +
                head * (scale - 1)) +
           arm * (side * .189f * shoulder + (x - side * .19f) * reach);
    p[1] = y + shift + arm * ((y - 1.41f) * reach - shift) +
           head * (y - 1.75f) * (scale - 1);
    p[2] = z + (z - .03f) * width * trunk + arm * (z - .015f) * reach +
           head * (z - .04f) * (scale - 1);
    return tint(p, h);
  }
  struct Prepared {
    Values values;
    Geometry geometry;
    StudioPose pose{};
    StudioContact contact;
    DragPreview preview;
    std::vector<std::array<float,4>> colors;
    std::vector<std::array<float,2>> uv;
    std::vector<unsigned> parents;
    size_t clothes=0,shirt=0;
    uint64_t ticket=0;
    bool bodyUploaded=false,flat=false,background=false,refreshContact=false;
    int pattern=-2,softness=0;
    size_t hairStart=0;
    std::vector<V> rest,restNormals;
    std::array<HandCut,2> hands;
    std::unique_ptr<avatelier::StudioDrape> drape;
    std::unique_ptr<GarmentPaint> board;
    bool activated=false;
    avatelier::RenderDevice device{};
    std::vector<graphics::vulkan::MeshVertex> vertices;
  };
  // One in flight and one replaceable request. The future is destroyed before
  // the immutable templates it reads, even when closing during a drag.
  using Job=std::unique_ptr<Prepared>;
  Values displayed{};
  std::atomic<uint64_t> revision{0};
  Mesh *backBody=nullptr,*backPreview=nullptr,*backContact=nullptr;
  Job queued,ready;
  std::future<Job> running;
  void cancelBuild(){
    ++revision;
    queued.reset();
    ready.reset();
  }
  void appendHair(Prepared& out,StudioPose& pose,bool separate,std::vector<DragPreview::UV>& coordinates,StudioHair& library){
    const auto& val=out.values;
    const auto& m=models[val[0]!=0];
    int layer=val[30];
    auto& g=out.geometry;
    auto paint=[&](V c){out.colors.push_back({c[0],c[1],c[2],1});};
    if (!layer && val[22]>=4 && library.load(val[22])) {
      // Fit the crown in head space. Length only affects the hanging ends.
      const float volume=1.f+(val[24]-40)*.002f;
      const float scale=val[1]/175.f*75.f/val[9];
      auto center=shape(val,{0,1.638f,m.head[2]+.013f},0,0);
      float sx=1.35f,sz=1.56f;
      if(val[22]==4){sx=1.57f;sz=1.76f;}
      if(val[22]==6){sx=1.88f;sz=2.05f;}
      auto start=I(g.p.size());
      if(separate)coordinates=library.flow;
      for(auto v:library.points){
        float down=std::max(0.f,.396f-v.y);
        glm::vec3 pos(v.x*sx*volume,(v.y-.401f)*1.45f*volume-down*(val[25]-48)*.012f,
                      (v.z-(val[22]==6?.009f:0.f))*sz*volume);
        // Short fringes need clearance over the Studio eye line. Fade
        // the lift into the temples so the side locks keep their length.
        if(val[22]==4 || val[22]==5 || val[22]>=8){
          float fringe=ramp((pos.z-.046f)/.042f)*ramp((.082f-std::abs(pos.x))/.028f);
          pos.y+=fringe*std::max(0.f,.051f-pos.y)*.65f;
        }
        // Keep the cap outside the skull, including on narrow sampled cards.
        glm::vec3 radius(.085f,.122f,.112f);
        auto r=glm::length(pos/radius);
        if(r>.1f&&r<1.f)pos/=r;
        auto normal=glm::normalize(glm::vec3(pos.x,pos.y*.65f,pos.z)+glm::vec3(0,.0001f,0));
        pose.bind(0,1.75f,0);
        g.p.push_back({center[0]+scale*pos.x,center[1]+scale*pos.y,center[2]+scale*pos.z});
        g.n.push_back({normal.x,normal.y,normal.z});
        paint(tint(hairs[val[23]],.9f+.14f*std::sin(v.x*360.f+v.z*175.f)));
      }
      for(size_t i=0;i<library.indices.size();i+=3){
        auto a=start+library.indices[i],b=start+library.indices[i+1],c=start+library.indices[i+2];
        g.f.insert(g.f.end(),{a,b,c});
        if(!separate)g.f.insert(g.f.end(),{c,b,a});
      }
    } else if (!layer && val[22]) {
      int style = val[22];
      float vol = val[24] * .00024f, len = val[25] * .002f;
      float cz = m.head[2] + .013f;
      const int rows = 45, cols = 144, pitch = cols + int(separate);
      I start = g.p.size();
      for (int j = 0; j <= rows; j++)
        for (int k = 0; k < pitch; k++) {
          float u = float(j) / rows, a = k * 6.2831853f / cols,
                front = std::cos(a), side = std::sin(a);
          float back = ramp((.52f - front) / 1.14f);
          float limit = 1.13f + .86f * back + .24f * std::abs(side) +
                        .06f * std::sin(5 * a);
          if (style == 2)
            limit += .20f * side * std::max(front, 0.f) + .065f * front;
          float b = .002f + u * limit;
          if(separate)coordinates.push_back({a*5.f,u});
          float phase = 44 * a + 6 * u + 1.5f * std::sin(7 * a);
          float ridge =
              (std::sin(phase) * .0012f + .0014f * std::sin(11 * a + 2 * u)) *
                  std::sin(b) -
              .010f * ramp((u - .92f) / .08f) * (1 - back);
          float drop = (style == 3   ? len
                        : style == 2 ? .032f
                                     : 0) *
                       back * ramp((u - .64f) / .36f);
          float r = std::sin(b);
          V normal = {side * r, std::cos(b), front * r};
          V p = {normal[0] * (.082f + vol + ridge) +
                     .009f * (style == 2) * std::cos(b),
                 1.638f + normal[1] * (.119f + vol + ridge) - drop,
                 cz + normal[2] * (.112f + vol + ridge) - drop * .26f};
          pose.bind(0,1.75f,0);
          g.p.push_back(shape(val,p, 0, 0));
          g.n.push_back(normal);
          paint(tint(hairs[val[23]], .86f + .14f * std::sin(phase) +
                                         .07f * std::sin(55 * a + u * 11)));
          if (j && k<cols) {
            I i = start + (j - 1) * pitch + k,
              l = start + (j - 1) * pitch + (k + 1) % pitch;
            g.f.insert(g.f.end(), {i, i + pitch, l, l, i + pitch, l + pitch});
          }
        }
    }
  }
  static void bindFingers(const Model& m,StudioPose& pose){
    for(size_t i=0;i<m.fingerVertices.size();i++){
      auto k=m.fingerVertices[i];
      pose.ids[k]=m.fingerIds[i];
      pose.weights[k]=m.fingerWeights[i];
    }
  }
  static void seedElbow(StudioPose& pose,StudioContact& contact,int softness){
    if(pose.interactive||!softness||pose.elbow<=2.f)return;
    float target=pose.elbow;
    for(pose.elbow=2.f;pose.elbow<target;pose.elbow+=.12f){
      pose.calculate(float(pose.preset),0,0);
      contact.seed(pose,1.f/60,softness/3.f);
    }
    pose.elbow=target;
  }
  void stopBuilds(){
    cancelBuild();
    // Join before EVEngine destroys the borrowed VkDevice.
    if(running.valid()){running.wait();running={};}
    shutdownDrape();
  }
  void startBuild(){
    if(!queued||running.valid())return;
    running=std::async(std::launch::async,[this,job=std::move(queued)]() mutable{
      if(job->ticket!=revision)return Job{};
      prepareBody(*job,job->pattern>=0);
      if(job->ticket!=revision)return Job{};
      const auto& v=job->values;
      auto &g=job->geometry;
      auto &m=models[v[0]!=0];
      job->hairStart=g.p.size();
      if(job->flat){
        StudioHair local;
        local.root=root;
        std::vector<DragPreview::UV> unused;
        appendHair(*job,job->pose,false,unused,local);
      }
      job->uv=makePalette(v,false,job->colors,job->clothes,job->shirt,job->hairStart);
      if(!v[30]){
        if(job->pose.interactive&&m.hasHands){
          bindFingers(m,job->pose);
          sliceHands(m,g,job->uv,job->pose,job->hands);
        }
        job->contact.bind(g,m,job->uv,job->parents,job->pose);
        seedElbow(job->pose,job->contact,job->softness);
      }
      job->preview.bind(nullptr,m,g,job->uv,job->parents,v[30],job->shirt,job->hairStart,v[1]/175.f);
      if(job->ticket!=revision)return Job{};
      if(job->pattern>=0){
        job->drape=std::make_unique<avatelier::StudioDrape>(root/"patterns",job->pattern,
          (job->pose.female?1398.f:1407.f)*job->pose.height,job->rest,m.body.f);
        if(job->board){
          rasterBoard(*job->board,*job->drape);
          job->board->prepareImages();
        }
        if(job->ticket!=revision)return Job{};
        job->drape->compile(job->device);
      }
      packSkin(job->vertices,job->pose);
      return std::move(job);
    });
  }
  bool queueBuild(){return queueWear(fitting?activePattern:-2);}
  bool queueWear(int pattern){
    if(!current||pattern< -2||pattern>=5||(pattern>=0&&val[30]))return false;
    for(int i : {0,10,11,12,13,14,15,23,26,27,28,30})
      if(val[i]!=displayed[i])return false;
    cancelBuild();
    queued=std::make_unique<Prepared>();
    queued->values=val;
    queued->ticket=revision;
    queued->background=true;
    queued->pattern=pattern;
    if(pattern>=0)queued->device=renderDevice();
    queued->softness=skinMode;
    queued->pose.interactive=ik.active;
    queued->pose.elbow=pattern==-2?pose.elbow:0;
    queued->pose.preset=pose.preset;
    queued->flat=!val[30]&&val[22]&&!useFibers();
    queued->refreshContact=!val[30]&&(pattern!=-2||queued->flat||!contactMesh||queued->pose.interactive!=pose.interactive);
    if(pattern>=0&&pattern!=activePattern&&!boards[pattern].mesh)
      queued->board=std::make_unique<GarmentPaint>();
    startBuild();
    return true;
  }
  int pollBuild(){
    using namespace std::chrono_literals;
    if(running.valid()){
      if(running.wait_for(0ms)!=std::future_status::ready)return 0;
      try{ready=running.get();}
      catch(const std::exception& e){
        std::cerr<<"Studio worker failed: "<<e.what()<<std::endl;
        if(!queued)return -1;
      }
      if(!ready||ready->ticket!=revision){
        ready.reset();startBuild();return 0;
      }
      if(ready->refreshContact)ready->contact.prepare(gfx,backContact);
      if(!ready->hands[0].tex.empty())uploadHands(ready->hands);
      return 0;
    }
    if(!ready)return 0;
    if(!ready->preview.mesh){
      ready->preview.mesh=backPreview;
      ready->preview.upload(gfx);
      backPreview=ready->preview.mesh;
      return 0;
    }
    if(!ready->bodyUploaded){
      backBody=uploadBody(backBody,ready->geometry,ready->uv,ready->pose,&ready->vertices);
      ready->bodyUploaded=true;
      return 0;
    }
    if(ready->drape&&!ready->activated){
      try{ready->drape->activate();}
      catch(const std::exception& e){std::cerr<<"Drape activation failed: "<<e.what()<<std::endl;ready.reset();return -1;}
      ready->activated=true;
      return 0;
    }
    if(ready->board){
      try{prepareBoard(ready->pattern,*ready->board,*ready->drape);}
      catch(const std::exception& e){std::cerr<<"Pattern upload failed: "<<e.what()<<std::endl;ready.reset();return -1;}
      std::swap(boards[ready->pattern],*ready->board);
      ready->board.reset();
      return 0;
    }
    auto job=std::move(ready);
    if(job->pattern!=-2){
      shutdownDrape();
      outfit.kind=0;
      fitting=job->pattern>=0;
      restP=std::move(job->rest);restN=std::move(job->restNormals);
      pose.sideBend=pose.forwardBend=pose.elbow=0;
    }
    val=job->values;
    finishBuild(*job,true);
    if(job->drape){
      sim=std::move(job->drape);
      showPattern(job->pattern);
    }
    return 1;
  }
  void prepareBody(Prepared& out,bool fitting){
    const auto& val=out.values;
    const auto &m = models[val[0] != 0];
    int layer = val[30];
    auto &pose=out.pose;
    pose.begin(val);
    auto &g=out.geometry;g = layer == 1 ? m.bones : layer == 2 ? m.muscles : m.body;
    auto &colors=out.colors;
    auto paint = [&](V c) { colors.push_back({c[0], c[1], c[2], 1}); };
    if (!layer) {
      for (int j = 0; j < 21; j++) {
        float w = j < 15 ? float(val[11 + j / 3] == 1 + j % 3)
                         : val[16 + j - 15] * .01f;
        if (!w)
          continue;
        const auto &morph = m.morph[j];
        for (size_t k = 0; k < morph.ids.size(); k++)
          for (int c = 0; c < 3; c++) {
            auto id = morph.ids[k];
            g.p[id][c] += w * morph.p[k][c];
            g.n[id][c] += w * morph.n[k][c];
          }
      }
    }
    for (size_t i = 0; i < g.p.size(); i++) {
      auto [x, y, z] = g.p[i];
      float u = std::abs(x);
      if (layer) {
        float arm = ramp((u - .17f) / .085f) * ramp((y - .78f) / .16f);
        pose.bind(x,y,arm);
        g.p[i] = shape(val,g.p[i], arm, 1 - ramp((y - .84f) / .15f));
        paint(layer == 1 ? V{.92, .79, .61} : V{.52, .082, .055});
        continue;
      }
      auto [arm, leg, eye] = m.regions[i];
      pose.bind(x,y,arm);
      V color = m.colors[i];
      if (!eye)
        for (int c = 0; c < 3; c++)
          color[c] *= tones[val[10]][c];
      // The body stays intact under separate fitted clothing shells.
      if (eye && z > m.head[2] + .099f && y > 1.630f && y < 1.633f &&
          std::abs(u - .031f) < .001f)
        color = {.83f, .81f, .78f};
      g.p[i] = shape(val,g.p[i], arm, leg);
      paint(color);
    }

    if(fitting&&!layer&&out.background){
      out.rest=g.p;out.restNormals=g.n;
    }else if(fitting&&!layer){
      restP=g.p;restN=g.n;
      if(test&&!input(82))cloth.bind(gfx,m,g,val[29]);
      if(test){
        auditBody.clear();
        for(auto &p:g.p)auditBody.push_back(FittedCloth::point(p));
      }
    }
    size_t clothes=g.p.size(),shirt=clothes;
    auto &shellSource=out.parents;
    if (!layer) {
      // Signed distances in neutral space keep sleeve, collar and leg openings
      // attached to the same triangles as the wearer changes shape.
      const int style = val[26];
      const float sleeveEnd[] = {.194f, .284f, .382f, .465f};
      const size_t nv = m.body.p.size();
      std::vector<float> edge(nv);
      std::vector<I> shell(nv);
      g.p.reserve(nv * 2);
      g.n.reserve(nv * 2);
      colors.reserve(nv * 2);
      for (int top = 0; top < 2; top++) {
        if(top){shirt=g.p.size();if(fitting)break;}
        const float ease = .003f + val[29] * .00012f * (top ? 1.f : .6f);
        const auto cloth = fabrics[val[top ? 27 : 28]];
        auto stitch = [&](V p, V n, V rest, float d, float arm) {
          pose.bind(rest[0],rest[1],arm);
          float trim = ramp(d / .012f);
          float offset = ease * (.64f + .36f * trim);
          for (int c = 0; c < 3; c++)
            p[c] += offset * n[c];
          g.p.push_back(p);
          g.n.push_back(n);
          V color = tint(cloth, .51f + .49f * trim);
          if (top && style == 3 && rest[2] > .055f && std::abs(rest[0]) < .006f)
            color = {.44f, .39f, .33f};
          if (top && style == 2 && std::abs(rest[1] - 1.35f) < .008f)
            color = fabrics[val[28]];
          paint(color);
          return I(g.p.size() - 1);
        };
        for (size_t i = 0; i < nv; i++) {
          auto [x, y, z] = m.body.p[i];
          float u = std::abs(x);
          float neck =
              1.485f - .048f * band(x, 0, .082f) * ramp((z + .035f) / .12f);
          float cut =
              sleeveEnd[style] - u + .34f * (y - 1.41f + .95f * (u - .19f));
          if (u < .16f)
            cut = .1f;
          float d = top ? std::min({neck - y, y - .956f, cut})
                        : std::min({.974f - y, y - (style == 1 ? .60f : .115f),
                                    .308f - u});
          edge[i] = d;
          if (d >= 0)
          {
            shellSource.push_back(unsigned(i));
            shell[i] = stitch(g.p[i], g.n[i], m.body.p[i], d,m.regions[i][0]);
          }
        }
        // Clip boundary triangles and close the rim against the body.
        for (size_t j = 0; j < m.body.f.size(); j += 3) {
          const I *tri = m.body.f.data() + j;
          int mask =
              (edge[tri[0]] >= 0) + (edge[tri[1]] >= 0) + (edge[tri[2]] >= 0);
          if (!mask)
            continue;
          if (mask == 3) {
            for (int k = 0; k < 3; k++)
              g.f.push_back(shell[tri[k]]);
            continue;
          }
          I poly[4], rim[2], under[2];
          int size = 0;
          for (int k = 0; k < 3; k++) {
            I a = tri[k], b = tri[(k + 1) % 3];
            bool inside = edge[a] >= 0;
            if (inside)
              poly[size++] = shell[a];
            if (inside == (edge[b] >= 0))
              continue;
            float t = edge[a] / (edge[a] - edge[b]);
            auto lerp = [&](const auto &stream) {
              V v;
              for (int c = 0; c < 3; c++)
                v[c] = stream[a][c] * (1 - t) + stream[b][c] * t;
              return v;
            };
            auto p = lerp(g.p), n = lerp(g.n);
            shellSource.insert(shellSource.end(),2,t<.5f?a:b);
            poly[size++] = rim[inside] = stitch(p,n,lerp(m.body.p),0,lerp(m.regions)[0]);
            auto rest=lerp(m.body.p);pose.bind(rest[0],rest[1],lerp(m.regions)[0]);
            under[inside] = I(g.p.size());
            g.p.push_back(p);
            g.n.push_back(n);
            paint(tint(cloth, .34f));
          }
          for (int k = 2; k < size; k++)
            g.f.insert(g.f.end(), {poly[0], poly[k - 1], poly[k]});
          g.f.insert(g.f.end(),
                     {rim[0], rim[1], under[0], under[0], rim[1], under[1]});
        }
      }
    }

    out.clothes=clothes;out.shirt=shirt;
  }
  Mesh *build(){
    cancelBuild();
    auto job=std::make_unique<Prepared>();
    job->values=val;
    job->pose.interactive=ik.active;
    prepareBody(*job,fitting);
    return finishBuild(*job,false);
  }
  using VertexStream=std::vector<graphics::vulkan::MeshVertex>;
  static void packSkin(VertexStream& vertices,const StudioPose& pose){
    vertices.resize(pose.ids.size());
    for(size_t i=0;i<vertices.size();++i){
      const auto &j=pose.ids[i];
      const auto &w=pose.weights[i];
      vertices[i].joints=glm::u16vec4(j[0],j[1],j[2],j[3]);
      vertices[i].weights=glm::vec4(w[0],w[1],w[2],w[3]);
    }
  }
  Mesh *uploadBody(Mesh *mesh,Geometry& g,const std::vector<DragPreview::UV>& uv,
                   const StudioPose& pose,VertexStream* packed){
    // Static mesh creation performs expensive immutable geometry processing.
    // Seed a tiny mesh once and stream edited vertices through the dynamic ring.
    if(!mesh){
      const unsigned tri[]={0,1,2};
      mesh=gfx->newMeshFromArrays(g.p[0].data(),g.n[0].data(),uv[0].data(),3,tri,3);
    }
    if(!mesh||!mesh->gpuHandle||pose.ids.size()!=g.p.size()||pose.weights.size()!=g.p.size())
      throw std::runtime_error("Failed to bind studio pose");
    // Vulkan streams position, normal and UV into this staging array while
    // preserving skin attributes. Fill both in one upload to avoid GPU readback.
    auto &vertices=static_cast<graphics::vulkan::GpuMesh*>(mesh->gpuHandle)->updateVertices;
    if(packed)vertices.swap(*packed);
    else packSkin(vertices,pose);
    mesh->markGpuSkinned(true);
    if(!mesh||!gfx->updateMeshVertices(mesh,g.p[0].data(),g.n[0].data(),uv[0].data(),
        int(g.p.size()),g.f.data(),int(g.f.size())))
      throw std::runtime_error("Studio upload failed");
    return mesh;
  }
  Mesh *finishBuild(Prepared& out,bool staged){
    const auto &m=models[val[0]!=0];
    int layer=val[30];
    auto &g=out.geometry;
    auto &colors=out.colors;
    auto &shellSource=out.parents;
    auto clothes=out.clothes,shirt=out.shirt;
    out.pose.elbow=pose.elbow;
    out.pose.forwardBend=pose.forwardBend;
    out.pose.sideBend=pose.sideBend;
    out.pose.preset=pose.preset;
    out.pose.breathing=pose.breathing;
    pose=std::move(out.pose);
    size_t hair=g.p.size(), hairIndex=g.f.size();
    const bool separate=!layer && val[22] && useFibers();
    fiberActive=separate;
    // Pigment and pose update independently of the fitted geometry.
    std::array<int,13> key{};
    for(int i=0;i<10;++i)key[i]=val[i];
    key[10]=val[22];key[11]=val[24];key[12]=val[25];
    const bool reuse=separate && fiberMesh && key==fiberKey;
    std::vector<std::array<float,2>> coordinates;
    if(!reuse&&!(staged&&out.flat))appendHair(out,pose,separate,coordinates,library);
    if(separate && !reuse){
      std::swap(previousFiberMesh,fiberMesh);
      fiberKey=key;
      auto center=deform({0,1.638f,m.head[2]+.013f},0,0);
      hairCenter={center[0],center[1],center[2]};
      const auto n=g.p.size()-hair;
      if(coordinates.size()!=n)throw std::runtime_error("Missing hair UV");
      // Smooth along a single lock only. HairDeck uses four vertices per
      // ring, while the procedural scalp uses 145 vertices per latitude including the seam.
      size_t stride=val[22]>=4 && library.loaded==val[22]?4:145;
      for(size_t first=0;first<n;){
        size_t end=first+stride;
        while(end<n && coordinates[end][1]>=coordinates[end-stride][1])end+=stride;
        for(size_t i=first;i<end;++i){
          auto lo=i-std::min<size_t>(2,(i-first)/stride)*stride;
          auto hi=i+std::min<size_t>(2,(end-1-i)/stride)*stride;
          auto &a=g.p[hair+lo], &b=g.p[hair+hi];
          glm::vec3 t{b[0]-a[0],b[1]-a[1],b[2]-a[2]};
          t=glm::dot(t,t)>1e-14f?glm::normalize(t):glm::vec3(0,-1,0);
          g.n[hair+i]={t.x,t.y,t.z};
        }
        first=end;
      }
      for(auto i=hairIndex;i<g.f.size();++i)g.f[i]-=I(hair);
      if(!fiberMesh){
        const unsigned tri[]={0,1,2};
        fiberMesh=gfx->newMeshFromArrays(g.p[hair].data(),g.n[hair].data(),coordinates.front().data(),3,tri,3);
      }
      if(!fiberMesh||!fiberMesh->gpuHandle)throw std::runtime_error("Hair buffer creation failed");
      auto& locks=static_cast<graphics::vulkan::GpuMesh*>(fiberMesh->gpuHandle)->updateVertices;
      locks.resize(n);
      for(auto &v:locks){v.joints=glm::u16vec4(0);v.weights=glm::vec4(1,0,0,0);}
      fiberMesh->markGpuSkinned(true);
      if(!gfx->updateMeshVertices(fiberMesh,g.p[hair].data(),g.n[hair].data(),coordinates.front().data(),
          int(n),g.f.data()+hairIndex,int(g.f.size()-hairIndex)))
        throw std::runtime_error("Hair mesh upload failed");
      g.p.resize(hair);g.n.resize(hair);g.f.resize(hairIndex);colors.resize(hair);
      pose.ids.resize(hair);pose.weights.resize(hair);
    }
    auto uv=staged?std::move(out.uv):makePalette(val,true,colors,clothes,shirt,hair);
    if(!staged&&ik.active&&!layer&&m.hasHands){
      bindFingers(m,pose);
      sliceHands(m,g,uv,pose,out.hands);
      uploadHands(out.hands);
    }
    auto mesh=staged?backBody:uploadBody(current,g,uv,pose,nullptr);
    ik.contactShift.fill(glm::vec3(0));
    if(staged){
      backBody=current;
      if(out.refreshContact)std::swap(contactMesh,backContact);

      backPreview=drag.mesh;
      out.preview.commits=drag.commits+1;
      drag=std::move(out.preview);
      skinContact=std::move(out.contact);
    }else{
      skinContact=StudioContact{};
      if(!layer){
        skinContact.bind(g,m,uv,shellSource,pose);
        skinContact.prepare(gfx,contactMesh);
      }
      drag.bind(gfx,m,g,uv,shellSource,layer,shirt,hair,val[1]/175.f);
    }
    gravity.invalidate();
    displayed=val;
    if(!out.hands[0].tex.empty())hands.swap(oldHands);
    if(!staged&&!layer)seedElbow(pose,skinContact,skinMode);
    pose.apply(mesh,float(pose.preset),0,0);
    current = mesh;
    updateIK();
    return mesh;
  }
};

} // namespace eve
