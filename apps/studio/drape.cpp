#include "drape.hpp"
#include "nedo_network.hpp"
#include "nedo_resident.hpp"
#include <map>
#include <algorithm>

namespace avatelier {
namespace {
#include "live/outfit.hpp"
#include "quad_surface.hpp"

GraphEdges graph(const Garment& g){
    GraphEdges result(g.positions_mm.size());
    for(auto &f:g.faces)for(int a:f.vertices)for(int b:f.vertices)
        if(a!=b)result[a].insert(b);
    return result;
}

void layout(StudioDrape& d,const Garment& g){
    struct Bounds {double x=1e9,y=1e9,X=-1e9,Y=-1e9;int id=0;};
    std::map<std::string,Bounds> parts;
    for(auto& f:g.faces)for(auto k:f.corners){
        auto& b=parts[f.panel];auto p=g.flat_mm[k];
        b.x=std::min(b.x,p[0]);b.y=std::min(b.y,p[1]);
        b.X=std::max(b.X,p[0]);b.Y=std::max(b.Y,p[1]);
    }
    int cols=int(std::ceil(std::sqrt(parts.size()))),id=0;
    double cell=.87/cols,extent=0;
    for(auto& [name,b]:parts){
        b.id=id++;
        extent=std::max({extent,b.X-b.x,b.Y-b.y});
    }
    double scale=(cell-.013)/extent;
    d.uv.resize(g.positions_mm.size());d.panel.resize(d.uv.size());
    for(auto& f:g.faces)for(int k=0;k<3;k++){
        auto& b=parts.at(f.panel);auto p=g.flat_mm[f.corners[k]];
        auto i=f.vertices[k];
        if(d.panel[i]&&d.panel[i]!=b.id+1)throw std::runtime_error("Expected independent sewing particles");
        d.panel[i]=uint8_t(b.id+1);
        d.uv[i]={float(.065+(b.id%cols+.5)*cell+(p[0]-(b.x+b.X)*.5)*scale),
                 float(.10+(b.id/cols+.5)*cell-(p[1]-(b.y+b.Y)*.5)*scale)};
        d.indices.push_back(i);
    }
}
Garment pattern(const std::filesystem::path& root,int id,double shoulder,Pieces& pieces){
    const char *names[]={"oxford.ava","dress.ava","blazer.ava","hoodie.ava"};
    auto load=[&](int k,Pieces &group){
        std::ifstream file(root/names[k]);
        if(!file)throw std::runtime_error("Missing Studio sewing pattern");
        std::ostringstream text;text<<file.rdbuf();
        return arrangeShirt(text.str(),shoulder,group);
    };
    auto g=load(id==4?2:id,pieces);
    if(id==4){
        Pieces inner;
        auto shirt=load(0,inner);
        addUnderShirt(g,pieces,shirt,inner);
    }
    return g;
}
}

struct StudioDrape::Impl {
    Network net;
    Pieces pieces;
    Garment g;
    Character prev,next;
    std::vector<Garment::Point> from,to;
    int style;
    bool submitted=false;
    std::unique_ptr<VulkanNet> gpu;
    QuadSurface surface;
    std::unique_ptr<ResidentCloth> solver;
    Impl(StudioDrape& d,const std::filesystem::path& root,int id,
         float shoulder,const std::vector<V>& rest,const std::vector<uint32_t>& faces)
      :net((root/"nedo.bin").string().c_str()),g(pattern(root,id,shoulder,pieces)),
       from(g.positions_mm),to(from),style(id),
       surface(d.surface,g){
        // Cluster in bind space only. Representatives follow Studio's actual
        // skin matrices, including the elbows and the user's body proportions.
        std::map<std::array<int,3>,uint32_t> cells;
        std::vector<int> map(rest.size(),-1);
        for(uint32_t i=0;i<rest.size();i++){
            auto p=rest[i];
            if(p[1]<.32f)continue;
            std::array<int,3> key{};
            for(int k=0;k<3;k++)key[k]=int(std::floor(p[k]*120));
            auto [it,inserted]=cells.emplace(key,uint32_t(d.sources.size()));
            if(inserted)d.sources.push_back(i);
            map[i]=int(it->second);
        }
        for(size_t i=0;i<faces.size();i+=3){
            int a=map.at(faces[i]),b=map.at(faces[i+1]),c=map.at(faces[i+2]);
            if(a>=0&&b>=0&&c>=0&&a!=b&&b!=c&&a!=c)
                prev.triangles.push_back({uint32_t(a),uint32_t(b),uint32_t(c)});
        }
        d.body.resize(cells.size());d.normals.resize(cells.size());
        prev.positions.resize(cells.size());prev.normals.resize(cells.size());
        next=prev;
        layout(d,g);surface.attachAtlas(d.uv);
    }
    void compile(StudioDrape& d,RenderDevice device){
        if(!device.device||gpu)throw std::invalid_argument("Invalid drape activation");
        const int id=style;
        gpu=std::make_unique<VulkanNet>(net,graph(g),"",device.gpu,device.device,device.queue,device.family);
        // Render indices have no spatial ordering guarantee. Use one box
        // per body triangle, including when arms separate from the torso.
        solver=std::make_unique<ResidentCloth>(*gpu,g,prev,id==4?5:10,id==4?5:6,0,
            [&](auto* vertices){surface.record(*gpu,vertices);},nullptr,false,false,1,false);

        std::cout<<"Studio XPBD "<<id<<" particles "<<d.uv.size()<<" panels "<<int(*std::max_element(d.panel.begin(),d.panel.end()))<<" collider "<<prev.triangles.size()<<std::endl;
    }
};
StudioDrape::StudioDrape(const std::filesystem::path& root,int style,float shoulder,
                         const std::vector<V>& rest,const std::vector<uint32_t>& faces){
    if(style<0||style>4)throw std::invalid_argument("Invalid Vulkan garment");
    impl=std::make_unique<Impl>(*this,root,style,shoulder,rest,faces);
}
StudioDrape::StudioDrape(RenderDevice device,const std::filesystem::path& root,int style,float shoulder,
                         const std::vector<V>& rest,const std::vector<uint32_t>& faces):StudioDrape(root,style,shoulder,rest,faces){compile(device);activate();}
void StudioDrape::compile(RenderDevice device){impl->compile(*this,device);}
void StudioDrape::activate(){
    if(!impl->solver||impl->submitted)throw std::logic_error("Invalid drape state");
    impl->submitted=true;
    impl->surface.initialize(*impl->gpu,surface);
}
bool StudioDrape::ready()const{
    auto& s=*impl->solver;
    return !s.pending||impl->gpu->device->getFenceStatus(*s.fence)==vk::Result::eSuccess;
}
StudioDrape::~StudioDrape(){if(impl&&impl->submitted)impl->gpu->queue.waitIdle();}
VkBuffer StudioDrape::buffer()const{return VkBuffer(*impl->surface.output->handle);}
void StudioDrape::step(){
    auto& m=*impl;
    auto& s=*m.solver;
    s.waitPrevious();
    for(size_t i=0;i<body.size();i++){
        auto p=body[i],n=normals[i];
        m.next.positions[i]={p[0],p[1],p[2]};
        m.next.normals[i]={n[0],n[1],n[2]};
    }
    if(!frame)m.prev=m.next;
    ++frame;
    s.sampleFrame=frame;
    s.pose[body.size()*16+7]=float(frame);
    if(frame<=270)guidePanels(m.g,m.pieces,frame,m.to);
    long long self=0,human=0;
    s.frame(m.g,m.prev,m.next,m.from,m.to,self,human);
    std::swap(m.prev,m.next);std::swap(m.from,m.to);
}
void StudioDrape::read(std::vector<V>& p){
    impl->solver->waitPrevious();
    Vec v(22*impl->surface.count);
    impl->gpu->transfer(impl->surface.output,v.data(),false);
    p.resize(uv.size());
    for(size_t i=0;i<p.size();i++)for(int k=0;k<3;k++){
        p[i][k]=v[22*i+k];
        if(!std::isfinite(p[i][k]))throw std::runtime_error("Invalid draped vertex");
    }
}
}
