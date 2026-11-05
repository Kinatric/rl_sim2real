#define D2_SIM_TESTING
#include "../src/rl_sim_mujoco_d2.cpp"

int main(){try {
    d2_terminal::Display display;
    Options options;options.headless=true;
    options.scene=fs::path(PROJECT_ROOT)/"src/d2_sim/models/scene_course.xml";
    Engine engine(options,display);
    auto* m=engine.model.get();auto* d=engine.data.get();
    mjtByte groups[6]{1,0,0,0,0,0};
    auto height=[&](double x,double y){
        const mjtNum from[3]{x,y,1},down[3]{0,0,-1};int hit=-1;
        const auto distance=mj_ray(m,d,from,down,groups,1,engine.base,&hit);
        require(distance>=0&&hit>=0&&m->geom_bodyid[hit]==0,"Terrain ray must hit static collision geometry");
        require(m->geom_contype[hit]!=0&&m->geom_conaffinity[hit]!=0,"Terrain is visual-only");
        return 1-distance;
    };
    require(std::abs(height(.7,.7))<1e-9,"Spawn region must remain flat");
    require(std::abs(height(1.7,0)-.05)<1e-6,"First stair is not 5 cm");
    require(std::abs(height(2.,0)-.10)<1e-6,"Second stair is not 10 cm");
    require(std::abs(height(2.3,0)-.15)<1e-6,"Third stair is not 15 cm");
    require(std::abs(height(0,2.45)-.125)<1e-6,"Ramp collision does not match its surface");
    const double rough=height(0,-1.74);
    require(rough>=.01&&rough<=.05,"Rough block height mismatch");
    require(std::abs(height(-1.825,0)-.05)<1e-6,"Stepping block height mismatch");
    std::cout<<"TERRAIN_PASS: flat spawn, stairs, ramp, rough ground, stepping blocks; all collidable\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
