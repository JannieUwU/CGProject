#include "planet_sandbox/renderer.h"
#include "planet_sandbox/celestial_optics.h"
#include "planet_sandbox/solar_system.h"
#include "planet_sandbox/viewing_history.h"
#include <cassert>
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace planet_sandbox;
int main() {
    {
        const auto project = make_solar_system_project();
        SceneSnapshot sky;
        RenderConfig c; c.width = 96; c.height = 72; c.celestial_sky = true;
        c.camera.yaw = .37; c.camera.pitch = -.2; c.camera.roll = .15;
        const auto first = render_scene(project, sky, c).image.rgb;
        assert(render_scene(project, sky, c).image.rgb == first);
        c.camera.target = {10, -8, 3}; sky.time = 200;
        assert(render_scene(project, sky, c).image.rgb == first);
        c.camera.yaw += .7;
        assert(render_scene(project, sky, c).image.rgb != first);
        c.camera.yaw = .37;
        assert(render_scene(project, sky, c).image.rgb == first);
        c.camera.roll += .5;
        assert(render_scene(project, sky, c).image.rgb != first);
        c.camera.roll = .15;
        c.width = 120; c.height = 90;
        render_scene(project, sky, c);
        c.width = 96; c.height = 72;
        assert(render_scene(project, sky, c).image.rgb == first);
        c.celestial_sky = false;
        assert(render_scene(project, sky, c).image.rgb != first);
        c.celestial_sky = true;
        assert(render_scene(project, sky, c).image.rgb == first);
    }
    {
        auto lunar=make_physical_solar_system_project(true);
        auto moon=lunar.bodies[9];moon.position={0,0,0};moon.radius=.5;moon.display_radius=.5;
        moon.rotation_period=0;moon.parent_id.clear();moon.appearance.clouds=0;moon.appearance.ring_width=0;
        lunar.bodies={moon};lunar.view_extent=1;lunar.display_scale=1;
        SceneSnapshot view;view.bodies={{"moon",{0,0,0},{},moon.mass,.5}};
        RenderConfig config;config.width=160;config.height=120;config.workers=1;
        const auto original=render_scene(lunar,view,config);
        lunar.bodies[0].appearance.primary="#ff0000";
        lunar.bodies[0].appearance.secondary="#00ff00";
        lunar.bodies[0].appearance.bands=30;
        const auto changed=render_scene(lunar,view,config);
        assert(original.image.rgb==changed.image.rgb && "Moon must use lunar imagery rather than generic procedural bands");
        assert(std::count(original.body_index.begin(),original.body_index.end(),0)>100);
    }
    Project p;p.bodies={{"sun","Sun",1,.1,{-10,0,0},{}},{"target","Target",1,.5,{0,0,0},{}}};p.view_extent=1;
    p.bodies[0].kind=BodyKind::Sun;
    SceneSnapshot snapshot;snapshot.bodies={{"sun",{-10,0,0},{},1,.1},{"target",{0,0,0},{},1,.5}};
    RenderConfig c;c.width=97;c.height=71;c.workers=1;c.camera.yaw=-1.4;
    const auto base=render_scene(p,snapshot,c);
    snapshot.bodies[1].position.z=.9;
    const auto shifted=render_scene(p,snapshot,c);assert(base.image.rgb!=shifted.image.rgb);
    snapshot.bodies[1].position.z=0;
    c.trace_x=48;c.trace_y=35;c.eclipses=true;
    const auto lit=render_scene(p,snapshot,c);
    p.bodies.push_back({"blocker","Blocker",1,.1,{-2,0,0},{}});
    snapshot.bodies.push_back({"blocker",{-2,0,0},{},1,.1});
    const auto dark=render_scene(p,snapshot,c);assert(dark.image.rgb!=lit.image.rgb);
    c.workers=4;const auto threaded=render_scene(p,snapshot,c);assert(dark.image.rgb==threaded.image.rgb);
    assert(dark.trace && threaded.trace);
    c.tone_mapping=true;c.exposure_ev=1;
    const auto mapped=render_scene(p,snapshot,c);assert(mapped.image.rgb!=threaded.image.rgb);
    const auto visible=display_transform(mapped.trace->resolved_linear_rgb,c.exposure_ev,true);
    for(int i=0;i<3;++i)assert(mapped.trace->display_rgb[i]==std::uint8_t(std::round(std::pow(std::clamp(visible[i],0.0,1.0),1/2.2)*255)));
    c.trace_x=c.trace_y=-1;c.temporal_view=true;
    auto fresh=render_scene(p,snapshot,c);const auto old=fresh;
    assert(accumulate_viewing_history(fresh,c,p.view_extent,old,c,p.view_extent,0,0)>0);
    assert(accumulate_viewing_history(fresh,c,p.view_extent,old,c,p.view_extent,1,0)==0);
    c.trace_x=48;c.trace_y=35;assert(accumulate_viewing_history(fresh,c,p.view_extent,old,c,p.view_extent,0,0)==0);
    auto moved=old;for(auto& id:moved.body_index)id=99;
    c.trace_x=c.trace_y=-1;
    assert(accumulate_viewing_history(fresh,c,p.view_extent,moved,c,p.view_extent,0,0)==0);
    c.temporal_view=false;assert(accumulate_viewing_history(fresh,c,p.view_extent,old,c,p.view_extent,0,0)==0);
    auto single=p;single.bodies.resize(1);single.bodies[0].position={0,0,0};single.bodies[0].display_radius=.5;
    SceneSnapshot star;star.bodies={{single.bodies[0].id,{0,0,0},{},1,.1}};
    c.camera={};c.exposure_ev=0;c.tone_mapping=false;c.trace_x=c.trace_y=-1;
    const auto raw=render_scene(single,star,c);c.tone_mapping=true;
    const auto tone=render_scene(single,star,c);assert(raw.linear_rgb==tone.linear_rgb);
    single.bodies[0].id="star-a";star.bodies[0].id="star-a";
    const auto renamed=render_scene(single,star,c);assert(renamed.linear_rgb==tone.linear_rgb);
    single.bodies[0].kind=BodyKind::Custom;single.bodies[0].id="moon";star.bodies[0].id="moon";
    single.bodies[0].appearance.ring_width=0;
    const auto large=render_scene(single,star,c);single.bodies[0].display_radius=.1;
    const auto small=render_scene(single,star,c);
    const auto count=[](const auto& f){return std::count(f.body_index.begin(),f.body_index.end(),0);};
    assert(count(large)>count(small));
    std::cout<<"3D render, eclipses, HDR trace and viewing history passed\n";
}
