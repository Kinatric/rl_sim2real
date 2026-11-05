#!/usr/bin/env python3
"""Regenerate ARM test fixtures from the original TorchScript/ONNX student export."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import onnx
from onnx import helper,numpy_helper,TensorProto
import torch

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--export',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args();source=a.export;out=a.output;out.mkdir(parents=True,exist_ok=True)
torch.set_num_threads(1)
model=torch.jit.load(str(source/'student.pt'),map_location='cpu').eval()
h=torch.zeros(1,1,128);c=torch.zeros_like(h);previous=np.zeros(12,dtype=np.float32);rows=[]
with torch.inference_mode():
    for k in range(1200):
        reset=k%137==0 or k in (1,2,599,600,601)
        if reset:h.zero_();c.zero_();previous.fill(0)
        x=np.zeros(45,dtype=np.float32)
        x[:3]=[.13*np.sin(k*.03)*.25,-.2*np.cos(k*.07)*.25,.025]
        x[3:6]=[.01*np.sin(k*.02),.02*np.cos(k*.01),-.9997]
        x[6:9]=[.3*np.sin(k*.006),.2*np.cos(k*.009),.4*np.sin(k*.008)]
        x[9:21]=.08*np.sin(k*.09+np.arange(12));x[21:33]=.02*np.cos(k*.09+np.arange(12));x[33:45]=previous
        action,h,c=model(torch.from_numpy(x[None,:]),h,c);previous=action.numpy()[0].copy()
        rows.append(np.concatenate(([float(reset)],x,previous,h.numpy().ravel(),c.numpy().ravel())).astype('<f4'))
np.stack(rows).tofile(out/'lstm_reference.f32')
model=onnx.load(str(source/'student.onnx'))
for node in model.graph.node:
    for names in [node.input,node.output]:
        for i,value in enumerate(names):
            if value=='h_next':names[i]='h_next_finite'
model.graph.initializer.append(numpy_helper.from_array(np.array(float('nan'),dtype=np.float32),'state_nan'))
model.graph.node.append(helper.make_node('Add',['h_next_finite','state_nan'],['h_next']))
onnx.checker.check_model(model);onnx.save(model,str(out/'nan_state.onnx'))
for kind in ['nan_c','wrong_shape','wrong_name','wrong_type','wrong_batch']:
    inputs=[helper.make_tensor_value_info('observation' if kind!='wrong_name' else 'obs',TensorProto.FLOAT if kind!='wrong_type' else TensorProto.DOUBLE,
                ['batch' if kind!='wrong_batch' else 2,46 if kind=='wrong_shape' else 45]),
            helper.make_tensor_value_info('h',TensorProto.FLOAT,[1,'batch',128]),helper.make_tensor_value_info('c',TensorProto.FLOAT,[1,'batch',128])]
    outputs=[];nodes=[]
    for name,shape in [('action',[1,12]),('h_next',[1,1,128]),('c_next',[1,1,128])]:
        outputs.append(helper.make_tensor_value_info(name,TensorProto.FLOAT,shape));value=np.zeros(shape,dtype=np.float32)
        if kind=='nan_c' and name=='c_next':value.fill(np.nan)
        nodes.append(helper.make_node('Constant',[],[name],value=numpy_helper.from_array(value)))
    model=helper.make_model(helper.make_graph(nodes,kind,inputs,outputs),opset_imports=[helper.make_opsetid('',17)],ir_version=8)
    onnx.checker.check_model(model);onnx.save(model,str(out/(kind+'.onnx')))
(out/'reference.json').write_text(json.dumps(dict(frames=1200,float32_per_frame=314,atol=1e-4,
    checkpoint_sha256=json.loads((source/'interface.json').read_text())['checkpoint_sha256'],
    reference_sha256=hashlib.sha256((out/'lstm_reference.f32').read_bytes()).hexdigest()),indent=2))
