persist studio = null
persist figure = null
persist dress = null
persist stage = null
persist sun = null
persist cameraRig = null
persist textFont = null
persist fontData = null
persist fonts = null
persist action = 0
persist mode = 0

eve_init = function() {
    gfx.setBackgroundColor(0.019, 0.029, 0.047, 1.0);
    cameraRig = eve.Camera3D();
    cameraRig.setEye(1.65, 1.12, 3.25);
    cameraRig.setTarget(0.0, 0.87, 0.0);
    cameraRig.setUp(0.0, 1.0, 0.0);
    cameraRig.setFov(32.0);
    cameraRig.setAmbient(0.15, 0.18, 0.23);
    cameraRig.setActive(true);
    sun = eve.Light3D();
    sun.setType("dir");
    sun.setDirection(-0.65, 0.92, 0.75);
    sun.setColor(1.65, 1.51, 1.38, 1.0);
    sun.setCastShadow(true);
    sun.setShadowStrength(0.70);
    sun.setShadowMethod("csm");
    sun.setShadowBias(0.0005);
    local rc = gfx.getRenderControl();
    rc.enable("shadow");
    rc.compile();
    studio = eve.Avatelier();
    mode = studio.init();
    if(studio.shirt()){
        cameraRig.setEye(1.38,1.43,1.92);
        cameraRig.setTarget(0.0,studio.style()==3?1.04:1.17,0.0);
    }
    fonts = eve.Font();
    fontData = fonts.newFontDataFromFile("DejaVuSans-Bold.ttf", 24);
    textFont = gfx.newFont(fontData, " ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789/.-:+[]()%!?=,_'");
    figure = eve.Renderable3D();
    figure.setMesh(studio.body());
    figure.setTint(1.0, 1.0, 1.0, 1.0);
    figure.setTexture(studio.skinTexture());
    figure.setMetallic(0.0);
    figure.setRoughness(0.53);
    dress = eve.Renderable3D();
    dress.setMesh(studio.skirt());
    local palette = [[0.032,0.34,0.43],[0.48,0.67,0.9],[0.73,0.22,0.06],[0.53,0.05,0.16],[0.095,0.14,0.22],[1.0,1.0,1.0]];
    local c = palette[studio.style()];
    dress.setTint(c[0],c[1],c[2],1.0);
    dress.setRoughness(0.86);
    stage = eve.Renderable3D();
    stage.setMesh(gfx.newMeshCylinder(80, 1, true));
    stage.setPosition(0.0, -0.055, 0.0);
    if(studio.style()) {
        stage.setScale(1.35,0.055,3.3);
        stage.setPosition(0.0,-0.055,1.2);
    } else stage.setScale(0.86, 0.055, 0.86);
    stage.setTint(0.085, 0.12, 0.165, 1.0);
    stage.setRoughness(0.9);
};
eve_update = function(dt) {
    action = studio.tick();
    if (action < 0) { action = 0; eve.bootBench <- true; }
};
function label(s,x,y,size,r,g,b) {
    gfx.drawText(textFont,s,x.tofloat(),y.tofloat(),r,g,b,1.0,size);
}
eve_render = function() {
    if (studio.shirt()) {
        local t=(action*120+studio.frame())/360.0;
        local angle=(studio.style()?0.32:0.68)+6.2831853*t;
        local radius=studio.style()==3?2.95:2.36;
        local z=0.0, focus=studio.style()==3?1.04:1.17;
        if(studio.style()){
            local blend=action<2?0.0:(action==2?studio.frame()/120.0:1.0);
            blend=blend*blend*(3.0-2.0*blend);
            radius+=(3.96-radius)*blend;
            focus+=(0.85-focus)*blend;
            if(action==3){
                local u=studio.frame()/30.0;
                z=studio.travel();
                angle=0.32+1.25*u/4.0;
            }
            figure.setPosition(0.0,0.0,z);
            dress.setPosition(0.0,0.0,z);
        }
        cameraRig.setEye(radius*sin(angle),1.43,z+radius*cos(angle));
        cameraRig.setTarget(0.0,focus,z);
    }
    gfx.clear();
    gfx.render3D();
    local moves = studio.shirt() ? [(studio.six()||studio.style())?"Sleeve join":"Shoulders","Sides + sleeves","Drape"] : ["Walk", "Squat", "Spin"];
    if(studio.style()) moves=["Sleeve join","Side seams","Lower arms","Walk"];
    local x = win.getWidth() - 184;
    local y = win.getHeight() - 54;
    label("AVATELIER", 36, 32, 1.08, 0.91, 0.96, 1.0);
    label("VULKAN   /   LIVE CLOTH", 37, 70, 0.55, 0.38, 0.82, 0.83);
    label("R9700", x, 35, 0.66, 0.64, 0.75, 0.84);
    label(mode == 3 ? "30 FPS VIDEO" : studio.fps().tostring() + " FPS", x, 60, 0.94, 0.92, 0.97, 1.0);
    for (local i = 0; i < moves.len(); ++i) {
        local ty = 176 + 44 * i;
        local chosen = i == action;
        if (chosen) gfx.drawSolidRect(36.0, ty.tofloat(), 3.0, 25.0, 0.22, 0.82, 0.81, 1.0);
        label("0"+(i+1).tostring(), 52, ty+3, 0.55, 0.43, 0.64, 0.73);
        local light = chosen ? 1.0 : 0.58;
        label(moves[i], 92, ty-1, 0.84, light, light, light);
    }
    local style=studio.style();
    label(style?["","07 PANELS","08 PANELS","08 PANELS","08 PANELS","15 PANELS"][style]:studio.six()?"COTTON   /   06 PANELS":studio.shirt()?"COTTON   /   02 PANELS":"F   FABRIC", 37, 371, 0.54, 0.45, 0.68, 0.78);
    label(style?["","Oxford","Hoodie","Waist dress","Blazer","Blazer + shirt"][style]:studio.six()?"Drop shoulder":studio.shirt()?"Side slit tee":studio.soft() ? "Soft drape" : "Pressed pleats", 37, 396, 0.82, 0.87, 0.95, 1.0);
    label("S   SKIN", 37, 456, 0.54, 0.45, 0.68, 0.78);
    label(studio.skin() ? "Elastic" : "Rigid", 37, 481, 0.82, 0.87, 0.95, 1.0);
    label(studio.paused() ? "PAUSED" : (studio.automatic() ? "AUTO PLAY" : "LOOP"), 37, y-40, 0.56, 0.48, 0.88, 0.85);
    gfx.drawSolidRect(37.0, (y-12).tofloat(), 194.0, 3.0, 0.20, 0.27, 0.33, 1.0);
    gfx.drawSolidRect(37.0, (y-12).tofloat(), 194.0*studio.frame()/120.0, 3.0, 0.26, 0.84, 0.83, 1.0);
    if (mode != 3) label(studio.shirt()?"R   Restart     S   Skin     Space   Pause     Esc   Exit":"1 - 3   Motion     A   Auto     Space   Pause     Esc   Exit", 37, y+3, 0.55, 0.90, 0.94, 0.97);
    studio.mark();
};

eve_quit = function() { if (studio != null) studio.shutdown(); };
