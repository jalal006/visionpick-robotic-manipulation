"""Image-only detector. Angle increases clockwise from image right, modulo pi."""
import math
import cv2
import numpy as np


def detect(image, config):
    x0,y0,x1,y1=config['roi']
    roi=image[y0:y1,x0:x1]
    hsv=cv2.cvtColor(roi,cv2.COLOR_BGR2HSV)
    boxes=[]
    for color,ranges in config['hues'].items():
        mask=np.zeros(hsv.shape[:2],np.uint8)
        for lo,hi in ranges:
            mask |= cv2.inRange(hsv,(lo,config['s_min'],config['v_min']),(hi,255,255))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        for contour in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
            x,y,w,h=cv2.boundingRect(contour)
            area=cv2.contourArea(contour)
            if x<=0 or y<=0 or x+w>=roi.shape[1] or y+h>=roi.shape[0]: continue
            if not config['area'][0]<=area<=config['area'][1]: continue
            (cx,cy),(a,b),degrees=cv2.minAreaRect(contour)
            if min(a,b)<=0 or area/(a*b)<config['fill_min']: continue
            if not config['aspect'][0]<=max(a,b)/min(a,b)<=config['aspect'][1]: continue
            angle=math.radians(degrees+(90 if b>a else 0)) % math.pi
            boxes.append((color,cx+x0,cy+y0,max(a,b),min(a,b),angle))
    return boxes
