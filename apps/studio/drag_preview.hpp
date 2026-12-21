#pragma once


// Retained drag geometry. Cluster by surface and rest-space cell; never
// share a representative between skin, eye, clothing or skeleton layers.
struct DragPreview {
    using UV = std::array<float,2>;
    using D = glm::vec3;
    struct Point {
        D p,n;
        I source;
        float arm,leg;
        bool garment, hairVertex;
    };
    std::vector<Point> points;
    std::vector<UV> tex;
    std::vector<D> pos,norm,delta,dn;
    std::vector<I> blocks, faces;
    std::vector<int> representative;
    graphics::Mesh* mesh=nullptr;
    int field=-1;
    int commits=0;
    glm::mat4 hair{1.f};
    static D point(V v){return {v[0],v[1],v[2]};}

    void bind(graphics::Graphics* gfx,const Model& m,const Geometry& g,
              const std::vector<UV>& uv, const std::vector<unsigned>& parent,
              int layer,size_t shirt,size_t hairStart,float scale){
        field=-1;hair=glm::mat4(1.f);++commits;
        points.clear();tex.clear();blocks.clear();
        std::vector<I> map(g.p.size());faces.clear();
        std::unordered_map<uint64_t,I> cells;
        cells.reserve(100000);
        representative.assign(m.body.p.size(),-1);
        for(size_t i=0;i<g.p.size();i++){
            D p=point(g.p[i]),q=p/scale;
            bool cloth=!layer&&i>=m.body.p.size()&&i<hairStart;
            bool eye=!layer&&i<m.body.p.size()&&m.regions[i][2]>0;
            int group=eye?1:cloth?(i<shirt?2:3):i>=hairStart?4:0;
            float step=layer?.005f:eye?.0007f:q.y>1.48f?.00165f:.006f;
            auto cell=[&](float v){return uint64_t(int((v+2.f)/step));};
            uint64_t key=cell(q.x)|(cell(q.y)<<16)|(cell(q.z)<<32)|(uint64_t(group)<<48);
            auto [it,fresh]=cells.try_emplace(key,I(points.size()));
            map[i]=it->second;
            if(!fresh)continue;
            size_t id=cloth?parent.at(i-m.body.p.size()):i;
            float arm=0,leg=0;
            if(!layer&&id<m.body.p.size()){
                arm=m.regions[id][0];leg=m.regions[id][1];
                if(!cloth)representative[id]=int(points.size());
            }else if(layer){
                arm=ramp((std::abs(q.x)-.17f)/.085f)*ramp((q.y-.78f)/.16f);
                leg=1-ramp((q.y-.84f)/.15f);
            }
            points.push_back({p,point(g.n[i]),I(i),arm,leg,cloth,!layer&&i>=hairStart});
            tex.push_back(uv[i]);
        }
        for(size_t i=0;i<g.f.size();i+=3){
            auto a=map[g.f[i]],b=map[g.f[i+1]],c=map[g.f[i+2]];
            if(a!=b&&b!=c&&c!=a)faces.insert(faces.end(),{a,b,c});
        }
        pos.resize(points.size());norm.resize(points.size());delta.resize(points.size());dn.resize(points.size());
        for(size_t i=0;i<points.size();i++){
            if(!(i%2048))blocks.push_back(I(i));
            pos[i]=points[i].p;norm[i]=points[i].n;
        }
        if(gfx)upload(gfx);
    }
    void upload(graphics::Graphics* gfx){
        const unsigned tri[]={0,1,2};
        if(!mesh)mesh=gfx->newMeshFromArrays(&pos[0].x,&norm[0].x,tex.front().data(),3,tri,3);
        if(!mesh||!gfx->updateMeshVertices(mesh,&pos[0].x,&norm[0].x,tex.front().data(),int(pos.size()),faces.data(),int(faces.size())))
            throw std::runtime_error("Drag preview allocation failed");
    }

    void update(graphics::Graphics* gfx,const StudioPose& pose,const Model& model,
                const std::array<int,31>& v,int id,int value){
        const float h=v[1]/175.f;
        const D center(0,1.638f,model.head[2]+.013f);
        if(field!=id){
            field=id;
            std::fill(delta.begin(),delta.end(),D(0));
            std::fill(dn.begin(),dn.end(),D(0));
            if(id>=16&&id<=21&&!v[30]){
                const auto& morph=model.morph[id-1];
                for(size_t k=0;k<morph.ids.size();k++){
                    int j=representative[morph.ids[k]];
                    if(j>=0){delta[j]=point(morph.p[k])*(h*.75f/v[9]);dn[j]=point(morph.n[k])*.01f;}
                }
            }else for(size_t i=0;i<points.size();i++){
                auto& src=points[i];D p=src.p/h;
                float trunk=(1-src.arm)*(1-ramp((p.y-1.46f)/.09f));
                float w=id==2?.0017f:id==4?.0017f*band(p.y,1.32f,.115f):
                    id==5?.002f*band(p.y,1.106f,.10f):id==6?.0017f*band(p.y,.932f,.104f):0;
                D d(w*p.x*trunk*(1-.72f*src.leg),0,w*(p.z-.03f)*trunk);
                if(id==1)d=p/175.f;
                if(id==3)d.x=.0018f*(trunk*p.x*band(p.y,1.41f,.095f)+std::copysign(.189f*src.arm,p.x));
                if(id==7)d=(p-D(std::copysign(.19f,p.x),1.41f,.015f))*(.0015f*src.arm);
                if(id==8)d.y=.00075f*ramp((p.y-.07f)/.85f)*(1-ramp((p.y-.94f)/.56f))*(1-src.arm);
                if(id==9)d=(p-D(0,1.75f,.04f))*ramp((p.y-1.46f)/.09f);
                if(id==29&&src.garment)d=src.n*(p.y>.956f?.00012f:.000072f);
                delta[i]=d*h;
            }
        }
        float amount=id==9?float(v[9])/value-1.f:float(value-v[id]);
        D scale(1);
        if(id==24)scale=D(1+amount*.002f);
        if(id==25)scale.y=1+amount*.006f;
        if(id==9)scale=D(1+amount);
        if(id==1)scale=D(float(value)/v[1]);
        auto pivot=(id==1?D(0):id==9?D(0,1.75f,.04f):center)*h;
        hair=glm::translate(glm::mat4(1),pivot)*glm::scale(glm::mat4(1),scale)*glm::translate(glm::mat4(1),-pivot);
        std::for_each(std::execution::par,blocks.begin(),blocks.end(),[&](I start){
            for(size_t i=start;i<std::min(points.size(),size_t(start)+2048);i++){
                auto& src=points[i];
                auto& ids=pose.ids[src.source];auto& weights=pose.weights[src.source];
                auto t=pose.palette[ids[0]]*weights[0];
                for(int k=1;k<4;k++)if(weights[k]>0)t+=pose.palette[ids[k]]*weights[k];
                auto point=glm::vec4(src.p+delta[i]*amount,1);
                if(src.hairVertex&&(id==24||id==25))point=hair*point;
                pos[i]=D(t*point);
                norm[i]=glm::mat3(t)*(src.n+dn[i]*amount);
            }
        });
        if(!gfx->updateMeshVertices(mesh,&pos[0].x,&norm[0].x,tex.front().data(),int(pos.size()),nullptr,0))
            throw std::runtime_error("Drag preview update failed");
    }
};
