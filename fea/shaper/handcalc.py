"""The shaper results again with a calculator, and how the solver got its own. Both show in the Shaper view."""
from math import pi, sqrt
METHOD=dict(
 solver='Veriment script on gmsh, PARDISO and SciPy, then Klipper\'s own shaper code',
 analysis='Natural frequencies and forced vibration of the whole machine, linear',
 mesh='About 690,000 nodes in 17 parts. Ten-node tets from the real CAD, up to 3 mm on the toolhead, 4 mm on the arms and 12 mm on the frame. A coarser mesh gave the same frequencies at the center within 1%',
 loads='Each motor shakes its belt, and an accelerometer on the toolhead listens, as Klipper does it',
 held='Rubber feet on a table. Screws, rails, belts and motors are springs with catalogue stiffness',
 assumes='4% damping. Printed walls are solid skin over softer infill. Each part is reduced to its slowest 30 shapes plus its exact stretch at every joint',
 accuracy='About 20% on frequency, until an accelerometer on the first corner says better')
def checks(poses):
    c=poses[0]; K9C,EA,KM=37e3,24.2e3,558.   # carriage N/mm, belt N, motor spring N/mm: the same inputs as machine.py
    rock=lambda h:h*h/(K9C*6**2)*1e3         # nozzle µm per N: ball tracks 6 mm either side of the carriage's middle
    belt=1e3/(EA*(1/153+1/219)); f,a=c['fr']['x']['all']['mzv'][0],c['fr']['x']['all']['mzv'][2]
    # head: hotend 86, crossing 53+25+50, carriages 32 g. Arms: 42.7+72.8 g each, half of it moving
    m=(86+53+25+50+32+115.5)*1e-6; k=1e3/c['soft'][1]; arm=next(q for q in c['modes'] if next(iter(q['flex']))!='Frame')  # the first mode that isn't the whole frame rocking
    return [
     dict(what='First head resonance, center Y',by_hand=round(sqrt(k/m)/2/pi,1),solved=arm['hz'],unit='Hz',how=f'√(k/m) ÷ 2π, one {m*1e6:.0f} g lump: the head plus half of both arms',note=f"Reads low: all the weight sits at the nozzle, the softest point ({c['soft'][1]} µm/N, solved)"),
     dict(what='Speed-up MZV allows, center X',by_hand=round(.12/(.5*.5858*(.375/f)**2)/100)*100,solved=a,unit='mm/s²',how=f'2.9 f² at {f:g} Hz, from Klipper\'s 0.12 mm corner rounding. 20,000 needs {sqrt(20000/2.91):.0f} Hz'),
     dict(what='Crossing carriage rocking, Y push',by_hand=round(rock(110),1),solved=round(c['push'][1]['c9cL-r9cL'],1),unit='µm/N',how='h² ÷ (k × 6²), nozzle 110 mm below the upper rail, k = 37 N/µm'),
     dict(what='Belt stretch, X push',by_hand=round(belt,1),solved=round(c['push'][0]['belt X'],1),unit='µm/N',how='1 ÷ EA(1/153 + 1/219), both belt runs sharing the pull'),
    ]
