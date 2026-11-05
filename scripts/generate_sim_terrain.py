#!/usr/bin/env python3
"""Deterministic, lightweight quadruped course; only Python's standard library."""
from pathlib import Path
import random
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

def generate():
    scene=ET.Element('mujoco',model='d2_quadruped_course')
    ET.SubElement(scene,'include',file='scene_flat.xml')
    asset=ET.SubElement(scene,'asset')
    for name,color in [('stairs','0.74 0.47 0.20 1'),('ramp','0.32 0.58 0.44 1'),('rough','0.43 0.46 0.50 1'),('stones','0.57 0.47 0.36 1')]:
        ET.SubElement(asset,'material',name='terrain_'+name,rgba=color,specular='0',shininess='0')
    # A convex wedge: +Y ascent, 1.8 m horizontal run, 0.25 m rise (~7.9 degrees).
    vertices=[]
    for x in (-.65,.65):
        for y,z in ((1.55,-.04),(3.35,-.04),(3.35,.25),(1.55,0)):
            vertices.extend((x,y,z))
    ET.SubElement(asset,'mesh',name='terrain_ramp_mesh',vertex=' '.join(map(str,vertices)))
    world=ET.SubElement(scene,'worldbody')
    def box(name,x,y,dx,dy,h,material):
        ET.SubElement(world,'geom',name=name,type='box',pos=f'{x:.6f} {y:.6f} {h/2:.6f}',
                      size=f'{dx/2:.6f} {dy/2:.6f} {h/2:.6f}',material='terrain_'+material,
                      friction='1.0 0.005 0.0001',group='0')
    # +X: ascend three 5 cm steps, cross a landing, then descend.
    x=1.55
    for i,(width,height) in enumerate(((.3,.05),(.3,.10),(.3,.15),(.6,.15),(.3,.10),(.3,.05))):
        name='d2_terrain_platform' if i==3 else f'terrain_stair_{i}'
        box(name,x+width/2,0,width,1.3,height,'stairs');x+=width
    ET.SubElement(world,'geom',name='terrain_ramp',type='mesh',mesh='terrain_ramp_mesh',
                  material='terrain_ramp',friction='1.0 0.005 0.0001',group='0')
    box('terrain_ramp_landing',0,3.65,1.3,.6,.25,'ramp')
    # -Y: shallow rough ground, small gaps and deterministic height variation.
    rng=random.Random(31500)
    for row in range(7):
        for col in range(5):
            box(f'terrain_rough_{row}_{col}',(col-2)*.42,-1.74-row*.38,
                .40,.36,rng.uniform(.01,.05),'rough')
    # -X: low stepping blocks with a 5 cm gap (not deep holes).
    for row in range(5):
        for col in range(3):
            box(f'terrain_stone_{row}_{col}',-1.825-row*.60,(col-1)*.60,
                .55,.55,.04+.01*((row+col)%3),'stones')
    ET.indent(scene,space='  ')
    return ET.tostring(scene,encoding='unicode',xml_declaration=True)+'\n'

if __name__=='__main__':
    path=ROOT/'src/d2_sim/models/scene_course.xml'
    path.write_text(generate(),encoding='utf-8')
    print(path)
