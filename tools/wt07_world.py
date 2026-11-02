#!/usr/bin/env python3
"""
wt07_world.py - World cua tuan 7: phong tuan 5 + mot hop KHONG co trong ban do.

Hop tim 0,6 x 0,6 m, cao 0,5 m, dat ngay tren duong thang tu diem xuat phat S toi goc dong nam
(dai nam, giua S va tru cyl_s). Ban do tuan 5 khong co hop nay, nen:
  - lan lap duong dau tien, planner ve duong thang xuyen qua hop;
  - khi LiDAR thay hop (obstacle_max_range 2,5 m), lop obstacle cua ca hai costmap danh dau no,
    controller ne trong local costmap, planner tinh lai duong vong (1 Hz) trong global costmap.

Khe trong de vong qua (he toa do world):
  phia bac: tu mep hop y = -1,5 toi day khoi island y = -0,6  -> 0,90 m (robot rong 0,38 m: qua duoc)
  phia nam: tu mep hop y = -2,1 toi dinh cyl_s y = -2,4       -> 0,30 m (khong qua duoc)

Cach chay:  python3 tools/wt07_world.py        (ghi worlds/wt07_room_obstacle.world)
"""

from pathlib import Path

import wt05_world as W

# (ten, loai, (cx, cy, sx, sy, yaw), chieu cao, mau) - he toa do WORLD.
# Trong frame map (goc = spawn 0; -1,8): tam hop o (1,0; 0,0).
OBSTACLE = ('wt07_obstacle', 'box', (1.0, -1.8, 0.6, 0.6, 0.0), 0.5, 'Gazebo/Purple')


def main():
    sdf = W.world_sdf()
    extra = W._model_sdf(*OBSTACLE)
    sdf = sdf.replace('  </world>', '    <!-- [WT07] vat can KHONG co trong ban do wt05_room -->\n'
                      + extra + '  </world>')
    sdf = sdf.replace('<world name="wt05_room">', '<world name="wt07_room_obstacle">')
    sdf = sdf.replace('SINH TU DONG boi tools/wt05_world.py', 'SINH TU DONG boi tools/wt07_world.py')
    out = Path(__file__).resolve().parent.parent / 'worlds' / 'wt07_room_obstacle.world'
    out.write_text(sdf)
    print(f'Da ghi {out} (phong tuan 5 + {OBSTACLE[0]} tai world {OBSTACLE[2][:2]})')


if __name__ == '__main__':
    main()
