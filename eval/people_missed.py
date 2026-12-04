#!/usr/bin/env python3
"""Orange clothing in the photos with no track in that direction. usage: people_missed.py <in.txt> <cache.npz> <out.jpg>
Counts person-like orange patches (by eye afterwards: the robot's own flag, fences etc. also show up)."""
import sys, subprocess, numpy as np, cv2
from camgeom import project, CAMS
from labels import odom_to_base
from m3_color_survey import masks, YAW_FIX
r = subprocess.run(['../install/operator_tracker/lib/operator_tracker/tracker_offline', 'people'], stdin=open(sys.argv[1]), capture_output=True, text=True, check=True)
R = np.array([l.split() for l in r.stdout.splitlines()], float); z = np.load(sys.argv[2], allow_pickle=True); d = {k: z[k] for k in ('t','stamp','pose','front','back')}
tot = conf = prob = 0; T = []
for i in range(len(d['t'])):
    q = R[(np.abs(R[:,0]-d['stamp'][i]) < .06) & (R[:,8] < 1)]; P = [(*odom_to_base(d['pose'][i], w[4], w[5]), int(w[2])) for w in q]
    for cam, key in (('front_camera','front'),('back_camera','back')):
        if not len(d[key][i]): continue
        im = cv2.imdecode(np.frombuffer(d[key][i], np.uint8), 1); sc = im.shape[1]/1280; M = masks(cv2.cvtColor(im, cv2.COLOR_BGR2HSV))['orange']
        M = cv2.morphologyEx(M, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8)); n, _, st, ce = cv2.connectedComponentsWithStats(M); us = []
        for x, y, s in P:
            uv, ok = project(cam, np.array([[x, y, .7]]), sc)
            if ok[0]: us.append((uv[0,0]+CAMS[cam]['K'][0,0]*sc*np.tan(np.radians(YAW_FIX[cam])), s, CAMS[cam]['K'][0,0]*sc/np.hypot(x, y)))
        for j in range(1, n):
            x, y, w, h, a = st[j]
            if h < 14 or w < 5 or not .9 < h/w < 5 or a < .35*w*h or y+h < im.shape[0]*.4 or y > im.shape[0]*.75: continue
            hit = [s for u, s, m in us if abs(u-ce[j,0]) < max(.5*m, w*.6)]
            tot += 1; conf += 2 in hit; prob += bool(hit)
            if not hit:
                p = cv2.copyMakeBorder(im, 60, 60, 60, 60, cv2.BORDER_CONSTANT); H = int(max(h, 30)); cx, cy = int(ce[j,0])+60, int(ce[j,1])+60
                c = p[max(0,cy-H):cy+H, max(0,cx-H):cx+H]; c = cv2.resize(c, (110,110)); cv2.putText(c, f"{d['t'][i]:.1f} {key[0]} h{h}", (2,106), 0, .36, (0,255,255), 1); T.append(c)
print(f'orange patches {tot}: confirmed track {conf} ({conf/max(tot,1):.2f}), any track {prob} ({prob/max(tot,1):.2f}), none {tot-prob}')
if T:
    T = [T[k] for k in np.unique(np.linspace(0, len(T)-1, 105).astype(int))]; T += [np.zeros((110,110,3),np.uint8)]*(-len(T) % 15)
    cv2.imwrite(sys.argv[3], np.vstack([np.hstack(T[k:k+15]) for k in range(0, len(T), 15)]))
