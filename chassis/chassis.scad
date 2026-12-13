// cyclevroom diwheel chassis: first draft
//
// Open in OpenSCAD (https://openscad.org). Window > Customizer gives you
// sliders and text boxes for every parameter below, so you can tune it
// without editing code. F5 = quick preview, F6 = full render, then
// File > Export > STL for printing (set `part` to "body" or "lid" first).
//
// Axes:  X = left/right (the axle direction, motors stick out ±X)
//        Y = front/back (front is Y=0, back is Y=body_d)
//        Z = up
//
// All dimensions in mm. Values marked MEASURE are placeholders: replace
// them with calipers readings from your actual parts.

/* [What to show] */
part = "exploded"; // [body, lid, assembled, exploded]

/* [Fit] */
// Extra clearance added to pockets. 0.2 is a reasonable start for FDM; lower it for a tighter fit
clearance = 0.2;
// Motor bore gets its own clearance, since you want this snug (superglue fills the rest)
motor_clearance = 0.1;

/* [Walls] */
wall = 3;          // side walls, and the floors between layers
floor_t = 2;       // bottom skin under the battery pocket

/* [Battery pocket: opens to the back] */
battery_w = 41;    // MEASURE  (left/right)
battery_d = 90;    // MEASURE  (front/back)
battery_h = 22;    // MEASURE  (height)

/* [Power wire channel: groove up the back face, battery pocket to tray] */
power_channel_w = 4;
power_channel_depth = 2.5;
// Left/right offset from center. Keep it clear of the stabilizer hole at 0
power_channel_x = -10;

/* [Stabilizer wire: hole front to back, between battery and motors] */
// Diameter of the stiff anti-flip wire
stabilizer_dia = 2.5;   // MEASURE
// Solid material left above and below the hole
stabilizer_wall = 2;

/* [Motor bore: one cylinder, open on both sides] */
motor_dia = 25  ;    // MEASURE  can diameter
motor_len = 25;    // MEASURE  can + gearbox length, shaft excluded (used only for the fit check)
// Front/back position of the axle, as a fraction of body depth (0.5 = centered)
axle_y_frac = 0.5;

/* [Wire channel: tray floor down into the motor bore] */
wire_slot_w = 8;   // left/right
wire_slot_d = 6;   // front/back

/* [Electronics tray: open top, runs front to back] */
// Tray width (left/right). 0 = span the full body width minus the side walls;
// any other value is a fixed, centered width
tray_w = 0;
tray_h = 35;       // MEASURE  tallest thing on the breadboard, plus jumper-wire headroom
// Set false to leave a front and back wall on the tray instead of open ends
tray_through = true;
// With tray_through, a low lip still runs across the front and back of the tray
// floor so parts can't slide out. 0 = no lip
tray_lip_height = 5;

/* [Body] */
// Width (left/right). Set to fit both motors end to end; grows automatically if
// the battery or tray need more
body_w_min = 130;
// Depth (front/back). Must be ≥ battery_d + wall
body_d = 120;

/* [Lid: mics and laser] */
lid_h = 16;
// Mic slots: vertical through-cuts near the left and right edges (max TDOA baseline)
mic_slot_x = 10;  // MEASURE  PCB thickness + solder joints
mic_slot_y = 17;   // MEASURE  PCB width
// How far in from the left/right edge each mic slot sits
mic_inset = 5;
// Two extra mic slots: one at the front-left corner, one at the back-right.
// Diagonal corners make the array non-collinear, which breaks the front/back ambiguity
corner_mics = true;
// How far the corner mic slots sit in from the front/back edge
mic_end_inset = 5;
// Laser slot: a rectangular channel that passes clean through the lid at an angle.
// Cross-section width, left/right
laser_slot_w = 15;
// Cross-section height, measured square to the slot's slant (not straight up)
laser_slot_h = 9;
// Slant in degrees from horizontal. Positive = the slot climbs toward the front, so the
// laser aims forward and up; negative = aims forward and down
laser_angle = 45;
// Where the slot crosses the middle of the lid's thickness, measured back from the front edge
laser_y = 25;

/* [Lid seam: skirts slide onto dovetail rails] */
// The lid's left and right sides drop down over the body as skirts. A dovetail
// rail on each body side slides into a matching groove in each skirt. Slide the
// lid on from the back; a solid stop at the front of each groove halts it flush.
// How far the skirts hang down over the body. Must stay above the motors
skirt_h = 16;
// Skirt thickness. Must be more than rail_depth so the groove has a back wall
skirt_t = 4;
// How far each rail sticks out from the body side
rail_depth = 2;
// Rail height where it meets the body wall
rail_base_h = 5;
// How much wider the rail tip is than its base, per edge (0 = plain tongue, no dovetail)
rail_flare = 1;
// Solid length at the front of each groove that stops the lid
stop_len = 4;
// Gap between rail and groove on every face. Raise it if the lid won't slide, lower it if it rattles
seam_clearance = 0.25;

/* [Rounded edges] */
// Lid: radius on the top edges and the vertical corners. Keep it ≤ skirt_t
lid_round_r = 3;
// Body: radius on the vertical corners and bottom edges. Keep it ≤ wall and ≤ floor_t
body_round_r = 2;

/* [Wheel check] */
wheel_dia = 200;   // from README: 20 cm target

/* [Hidden] */
$fn = 96;
eps = 0.01;
big = 1000;

// ---------- derived layout ----------

body_w = max(body_w_min, max(battery_w, tray_w, wire_slot_w) + 2*clearance + 2*wall);

// Actual width cut for the tray, clearance included
tray_cut_w = tray_w > 0 ? tray_w + 2*clearance : body_w - 2*wall;
tray_x0    = (body_w - tray_cut_w)/2;

battery_z0 = floor_t;
battery_z1 = battery_z0 + battery_h + clearance;

bore_r  = motor_dia/2 + motor_clearance;
// The web between the battery pocket and the motor bore is thick enough to hold the
// stabilizer hole, or `wall` thick, whichever is more.
stab_hole_d = stabilizer_dia + 2*clearance;
battery_motor_gap = max(wall, stab_hole_d + 2*stabilizer_wall);
stab_z  = battery_z1 + battery_motor_gap/2;
axle_z  = battery_z1 + battery_motor_gap + bore_r;
axle_y  = body_d * axle_y_frac;

tray_z0 = axle_z + bore_r + wall;
body_h  = tray_z0 + tray_h;

lid_w    = body_w + 2*(seam_clearance + skirt_t);
rail_z   = body_h - skirt_h/2;   // rails sit halfway down the skirts
rail_tip_h = rail_base_h + 2*rail_flare;

// ---------- sanity checks (see the console after F5) ----------

echo(str("Body: ", body_w, " W x ", body_d, " D x ", body_h, " H"));
echo(str("Lid:  ", lid_w, " W x ", body_d, " D x ", lid_h, " H, plus ", skirt_h, " skirts"));
echo(str("Axle height above body bottom: ", axle_z));
echo(str("Ground clearance under body: ", wheel_dia/2 - axle_z));

if (2*motor_len > body_w)
    echo(str("NOTE: motors (", 2*motor_len, " total) are longer than the body is wide (",
             body_w, "); they will stick out ", (2*motor_len - body_w)/2, " per side"));
if (battery_d + wall > body_d)
    echo("WARNING: battery pocket is deeper than the body; increase body_d");
if (axle_z > wheel_dia/2)
    echo("WARNING: body bottom hangs below the wheels; it will drag on the ground");
if (body_h - skirt_h < axle_z + motor_dia/2 + 1)
    echo("WARNING: lid skirts come down far enough to hit the motors; reduce skirt_h");
if (rail_tip_h + 2*seam_clearance > skirt_h - 2)
    echo("WARNING: rails are too tall for the skirts; reduce rail_base_h or rail_flare, or raise skirt_h");
if (skirt_t < rail_depth + seam_clearance + 1)
    echo("WARNING: skirt_t is too thin to hold the groove; raise skirt_t or lower rail_depth");
if (mic_inset < tray_x0)
    echo("WARNING: mic slots sit over solid wall, not the tray; widen tray_w or raise mic_inset");
if (abs(power_channel_x) < (power_channel_w + stab_hole_d)/2 + 1)
    echo("WARNING: power wire channel runs into the stabilizer hole; move power_channel_x");
if (abs(power_channel_x) + power_channel_w/2 > battery_w/2)
    echo("NOTE: power wire channel starts outside the battery pocket's width");
if (lid_round_r > skirt_t)
    echo("WARNING: lid_round_r is bigger than skirt_t; the skirt ends will be cut away");
if (body_round_r > min(wall, floor_t))
    echo("WARNING: body_round_r is bigger than wall or floor_t; rounding will eat into the tray or battery pocket");
if (body_h + lid_h - axle_z > wheel_dia/2)
    echo("WARNING: top of lid is outside the wheel radius; it can hit the ground if the body swings");

// ---------- helpers ----------

// A box from the origin to `size` with its vertical edges rounded to radius r,
// and its top and/or bottom edges rounded too. Unrounded faces stay flat.
module rounded_box(size, r, top = true, bottom = true) {
    if (r <= 0) {
        cube(size);
    } else {
        hull()
            for (x = [r, size.x - r], y = [r, size.y - r])
                translate([x, y, 0]) {
                    if (bottom) translate([0, 0, r]) sphere(r, $fn = 48);
                    else        cylinder(r = r, h = r, $fn = 48);
                    if (top)    translate([0, 0, size.z - r]) sphere(r, $fn = 48);
                    else        translate([0, 0, size.z - r]) cylinder(r = r, h = r, $fn = 48);
                }
    }
}

// ---------- seam ----------

// Dovetail cross-section in the XZ plane for the right-hand rail: x = 0 is the
// body's side face, +x points outward, z = 0 is the rail's center line.
// `grow` enlarges it on every face (used to cut the groove).
module rail_profile(grow = 0) {
    offset(delta = grow)
        polygon([[-1,          -rail_base_h/2],   // starts 1 mm inside the wall so it fuses
                 [0,           -rail_base_h/2],
                 [rail_depth,  -rail_tip_h/2],
                 [rail_depth,   rail_tip_h/2],
                 [0,            rail_base_h/2],
                 [-1,           rail_base_h/2]]);
}

// Both rails (or both grooves), running along Y from y0 to y1, at height z.
module rails(y0, y1, z, grow = 0) {
    for (side = [0, 1])
        translate([side ? body_w : 0, y1, z])
            mirror([side ? 0 : 1, 0, 0])
                rotate([90, 0, 0])            // profile's 2D y becomes Z; extrusion runs toward -Y
                    linear_extrude(y1 - y0)
                        rail_profile(grow);
}

// ---------- parts ----------

module body() {
    // Rails start stop_len back from the front face, where the lid's stops land,
    // and end where the back corners start to round off
    rails(stop_len, body_d - body_round_r, rail_z);
    difference() {
        union() {
            rounded_box([body_w, body_d, body_h], body_round_r, top = false, bottom = true);
            // Tray lips, front and back, one wall thick
            if (tray_through && tray_lip_height > 0)
                for (y = [0, body_d - wall])
                    translate([tray_x0, y, tray_z0 - eps])
                        cube([tray_cut_w, wall, min(tray_lip_height, tray_h) + eps]);
        }

        // Battery pocket: centered left/right, open out the back
        translate([(body_w - battery_w)/2 - clearance,
                   body_d - battery_d - clearance,
                   battery_z0])
            cube([battery_w + 2*clearance, battery_d + clearance + eps, battery_h + clearance]);

        // Power wire channel: a groove in the back face from the top of the
        // battery pocket up into the tray (over the back lip, if there is one)
        power_top_z = tray_through ? tray_z0 + min(tray_lip_height, tray_h) : body_h;
        translate([body_w/2 + power_channel_x - power_channel_w/2,
                   body_d - power_channel_depth,
                   battery_z1 - eps])
            cube([power_channel_w, power_channel_depth + eps, power_top_z - battery_z1 + 2*eps]);
        // ...and a full-thickness notch through the back lip, so the wire drops into the tray
        if (tray_through && tray_lip_height > 0)
            translate([body_w/2 + power_channel_x - power_channel_w/2,
                       body_d - wall - eps,
                       tray_z0 - eps])
                cube([power_channel_w, wall + 2*eps, min(tray_lip_height, tray_h) + 2*eps]);

        // Stabilizer wire hole: centered left/right and in the web, front to back
        translate([body_w/2, -eps, stab_z])
            rotate([-90, 0, 0])
                cylinder(d = stab_hole_d, h = body_d + 2*eps, $fn = 32);

        // Motor bore: straight through, left to right
        translate([-eps, axle_y, axle_z])
            rotate([0, 90, 0])
                cylinder(r = bore_r, h = body_w + 2*eps);

        // Wire channel: from the tray floor down into the middle of the bore
        translate([(body_w - wire_slot_w)/2, axle_y - wire_slot_d/2, axle_z])
            cube([wire_slot_w, wire_slot_d, tray_z0 - axle_z + eps]);

        // Electronics tray: open top. With tray_through the ends are open above
        // the lips; otherwise (and always below the lip height) it stops at the
        // front and back walls.
        lip_h = (tray_through && tray_lip_height > 0) ? min(tray_lip_height, tray_h) : 0;
        translate([tray_x0, wall, tray_z0])
            cube([tray_cut_w, body_d - 2*wall, tray_h + eps]);
        if (tray_through)
            translate([tray_x0, -eps, tray_z0 + lip_h])
                cube([tray_cut_w, body_d + 2*eps, tray_h - lip_h + eps]);
    }
}

// Modeled in the body's coordinates: z = 0 is where the lid sits on top of the
// body, and the skirts hang below that to z = -skirt_h.
module lid() {
    difference() {
        // One rounded block covering top plate and skirts...
        translate([-(seam_clearance + skirt_t), 0, -skirt_h])
            rounded_box([lid_w, body_d, skirt_h + lid_h], lid_round_r, top = true, bottom = false);
        // ...hollowed out underneath where the body goes, leaving the skirts
        translate([-seam_clearance, -1, -skirt_h - 1])
            cube([body_w + 2*seam_clearance, body_d + 2, skirt_h + 1]);

        // Grooves: open at the back, closed for stop_len at the front
        rails(stop_len - seam_clearance, body_d + 1, rail_z - body_h, seam_clearance);

        // Mic slots, left and right, centered front/back over the axle
        for (x = [mic_inset, body_w - mic_inset - mic_slot_x])
            translate([x, axle_y - mic_slot_y/2, -eps])
                cube([mic_slot_x, mic_slot_y, lid_h + 2*eps]);

        // Corner mic slots: front-left and back-right
        if (corner_mics)
            for (xy = [[mic_inset,                         mic_end_inset],
                       [body_w - mic_inset - mic_slot_x,   body_d - mic_end_inset - mic_slot_y]])
                translate([xy[0], xy[1], -eps])
                    cube([mic_slot_x, mic_slot_y, lid_h + 2*eps]);

        // Laser slot: centered left/right. Modeled as a long box lying along
        // Y, then tipped about X so its front end rises by laser_angle.
        translate([body_w/2, laser_y, lid_h/2])
            rotate([-laser_angle, 0, 0])
                cube([laser_slot_w + 2*clearance, big, laser_slot_h + 2*clearance], center = true);
    }
}

// ---------- layout ----------

module colored_body() color("SteelBlue") body();
module colored_lid()  color("Orange")    lid();

if (part == "body") {
    body();
} else if (part == "lid") {
    // Flipped upside down for printing: top face on the bed, skirts up
    translate([0, body_d, lid_h]) rotate([180, 0, 0]) lid();
} else if (part == "assembled") {
    colored_body();
    translate([0, 0, body_h]) colored_lid();
} else { // exploded
    colored_body();
    // Lid pulled back along its slide direction, ready to slide forward onto the rails
    translate([0, body_d * 0.75, body_h]) colored_lid();
    // Ghost motors and axle line, to help eyeball the fit
    %translate([body_w/2 - motor_len, axle_y, axle_z]) rotate([0, 90, 0])
        cylinder(d = motor_dia, h = 2*motor_len);
}
