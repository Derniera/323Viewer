"""Master dimensions with sources.  M factory manual (page of the PDF) | S Mazda service data of the same BP engine (MX-5 1.8) | C parts catalogue
P measured from square-on photos | D derived from other known dimensions | E estimated"""
import re
DIM = {}
_raw = """
bore|83.0|mm|S|Cylinder bore 83.000-83.019
stroke|85.0|mm|S|Stroke
bore_pitch|92.5|mm|P|Bore spacing, +-0.5 (head gasket photo)
rod|132.9|mm|S|Con-rod centre to centre 132.85-132.95
deck|206.5|mm|C|Crank centre to block deck (piston maker data)
block_h|221.5|mm|S|Block height deck to oil-pan face
head_h|133.9|mm|S|Cylinder head height 133.81-134.01
main_j|49.95|mm|S|Main journal 49.938-49.956
pin_j|44.95|mm|S|Crankpin 44.940-44.956
big_end|48.0|mm|S|Con-rod big-end bore 48.000-48.016
piston_d|82.96|mm|S|Piston diameter 82.954-82.974
pin_d|19.99|mm|S|Piston pin 19.987-19.993
valve_in|33.0|mm|C|Intake valve head
valve_ex|28.0|mm|C|Exhaust valve head
valve_len|102.0|mm|C|Valve length
stem_in|5.97|mm|S|Intake valve stem 5.970-5.985
stem_ex|5.94|mm|C|Exhaust valve stem
valve_ang|25.0|deg|D|Valve angle from cylinder axis (50 deg included)
cam_j|25.95|mm|S|Camshaft journal 25.940-25.965
lobe_in|44.09|mm|S|Intake cam lobe height 44.094
lobe_ex|44.60|mm|S|Exhaust cam lobe height 44.600
cam_cc|154.0|mm|D|Camshaft spacing (belt length check: 144.9 of 145 teeth)
cam_z|134.0|mm|D|Camshaft axis above the deck
belt_z|145|teeth|C|Timing belt teeth, 8 mm pitch
belt_w|22.0|mm|C|Timing belt width
cam_t|46|teeth|P|Camshaft pulley teeth (counted)
crk_t|23|teeth|P|Crankshaft sprocket teeth (half of cam)
clutch_d|200|mm|C|Clutch disc diameter, 20 splines (LuK 620 3159 00)
wheelbase|2605|mm|C|Wheelbase
track|1460|mm|C|Track front and rear
disc_f|257|mm|M561|Front disc diameter, 22 mm thick, ventilated
disc_f_h|47|mm|C|Front disc height
drum|200|mm|C|Rear brake drum inner diameter (wear limit 201.5)
wheel_cyl|19.0|mm|M561|Rear wheel cylinder bore
lining|4.0|mm|M561|Rear brake lining thickness, new (35 x 192 mm, limit 1.0)
pcd|100|mm|M613|Wheel bolt circle, 4 studs
et|45|mm|M613|Wheel offset, 14 x 5.5JJ
shaft_L|372.4|mm|M512|Left drive shaft, joint centre to joint centre
shaft_R|429.9|mm|M512|Right drive shaft, joint centre to joint centre
shaft_d|23.0|mm|M512|Drive shaft diameter
jshaft|339.6|mm|M512|Joint shaft length, 26 mm diameter
jshaft_d|26.0|mm|M512|Joint shaft diameter
bar_f|24.0|mm|M615|Front stabilizer bar diameter
bar_r|16.0|mm|M615|Rear stabilizer bar diameter
camber_f|-0.733|deg|M615|Front camber
caster|1.917|deg|M615|Caster
sai|13.367|deg|M615|Steering axis inclination
camber_r|-0.817|deg|M615|Rear camber
rack|138.0|mm|M535|Steering rack stroke
steer_arm|120.3|mm|D|Steering arm length from the steering axis (solved from rack stroke and steering angles)
steer_in|40.0|deg|M615|Maximum steering angle, inner wheel
steer_out|33.0|deg|M615|Maximum steering angle, outer wheel
spring_f_L|340|mm|C|Front spring free length (KYB RD1430), 147 outside, 12 wire
spring_r_L|396|mm|C|Rear spring free length (Monroe SP0472), 11.1 wire
brg_f|74|mm|C|Front wheel bearing 40 x 74 x 40
booster|239|mm|M561|Brake booster diameter
mc_bore|23.8|mm|M561|Brake master cylinder bore
"""
for l in _raw.strip().splitlines():
    a, v, u, s, n = l.split('|'); DIM[a] = (float(v), u, s, n)


class _D:
    def __getattr__(s, k): return DIM[k][0]


d = _D()
