import json
import math
from pathlib import Path
import sys
import cv2
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from camera_scene import layout
from block_detector import detect

CAM=json.loads((ROOT/'config/camera.json').read_text())
CFG=json.loads((ROOT/'config/detector.json').read_text())


def test_repeatable_clearance():
    for seed in range(30):
        blocks=layout(CAM,seed)
        assert blocks==layout(CAM,seed)
        for i,b in enumerate(blocks):
            r=math.hypot(*CAM['block_size'][:2])/2
            assert .3+r<b['x']<1.1-r
            assert -.6+r<b['y']<.6-r
            assert abs(b['x']-.6)>.09+r or abs(b['y']-.13)>.12+r
            for a in blocks[:i]:
                assert math.hypot(b['x']-a['x'],b['y']-a['y'])>2*r+CAM['clearance']
    assert layout(CAM,7,True)==[]
    with pytest.raises(ValueError): layout(dict(CAM,bounds=[0,0,0,0]),1)


@pytest.mark.parametrize('angle',[-85,-40,0,55,88])
def test_rotations_and_wrap(angle):
    hsv=np.zeros((480,640,3),np.uint8)
    for i,hue in enumerate([178,60,120]):
        corners=cv2.boxPoints(((120+i*170,200),(64,30),angle)).astype('int32')
        cv2.fillConvexPoly(hsv,corners,(hue,225,225))
    hsv[30,30]=(0,255,255)
    boxes=detect(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),CFG)
    assert {b[0] for b in boxes}=={'red','green','blue'}
    for _,x,y,w,h,theta in boxes:
        assert abs((math.degrees(theta)-angle+90)%180-90)<3
        assert abs(y-200)<2


def test_clipped_square_merged_blank():
    image=np.zeros((480,640,3),np.uint8)
    assert detect(image,CFG)==[]
    for a,b in [((0,35),(70,65)),((100,100),(150,150)),((200,200),(335,230))]:
        cv2.rectangle(image,a,b,(0,0,255),-1)
    assert detect(image,CFG)==[]


def test_sort_spawn_envelopes_fit_roi_and_clear_obstacles():
    from manipulation_scene import workcell
    config=json.loads((ROOT/'config/sorting.json').read_text())
    radius=math.hypot(*CAM['block_size'][:2])/2
    focal=CAM['width']/2/math.tan(CAM['horizontal_fov']/2)
    scale=focal/(CAM['position'][2]-.32)
    left,top,right,bottom=CFG['roi']
    red,green=config['spawn'].values()
    assert red[1][0]-green[1][1] > 2*radius+.035
    for xs,ys,_ in (red,green):
        for x in xs:
            for y in ys:
                u=CAM['width']/2-(y-CAM['position'][1])*scale
                v=CAM['height']/2-(x-CAM['position'][0])*scale
                assert min(u-left,right-u,v-top,bottom-v)>radius*scale
                for box in workcell(True)['objects']:
                    if box['id']=='visionpick_table':
                        continue
                    assert any(abs(a-b)>size/2+radius+CAM['clearance']
                               for a,b,size in zip((x,y),box['pose'],box['dimensions']))
    assert len({o['id'] for o in workcell(True)['objects']})==12
