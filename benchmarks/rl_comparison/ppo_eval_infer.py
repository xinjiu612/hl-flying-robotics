"""Portable deterministic actor. Python requires only the standard library.
python ppo_eval_infer.py <checkpoint.npz> --header <policy.hpp>
Compile unchanged sim_runner.cpp with -DPOLICY_HEADER='"policy.hpp"' and -ffp-contract=off.
Or import load_policy(file) and call it with one 20-value observation.
Weights have shape [out,in]. No preprocessing or exploration outside this file.
"""
import ast, math, struct, sys, zipfile, argparse, array
from pathlib import Path

def read_checkpoint(path):
    arrays={}
    with zipfile.ZipFile(path) as z:
        for key in z.namelist():
            data=z.read(key)
            assert data[:6]==b'\x93NUMPY'
            hlen=struct.unpack_from('<H' if data[6]==1 else '<I',data,8)[0]
            start=10 if data[6]==1 else 12
            hdr=ast.literal_eval(data[start:start+hlen].decode().strip())
            assert not hdr['fortran_order']
            raw=data[start+hlen:]
            dtype=hdr['descr']
            if dtype=='<f4':
                val=array.array('f')
                val.frombytes(raw)
                if sys.byteorder!='little':val.byteswap()
                assert len(val)==math.prod(hdr['shape'])
            elif dtype=='<i8':val=struct.unpack('<q',raw)[0]
            elif dtype=='<f8':val=struct.unpack('<d',raw)[0]
            elif dtype.startswith('<U'):val=raw.decode('utf-32-le')
            else:raise ValueError(dtype)
            arrays[key[:-4]]=val
    assert arrays['activation']=='tanh'
    return arrays

class Policy:
    def __init__(self,file):
        d=self.data=read_checkpoint(file)
        self.layers=[]
        width=20
        while 'W'+str(len(self.layers)) in d:
            i=str(len(self.layers))
            w,b=d['W'+i],d['b'+i]
            assert len(w)==len(b)*width
            self.layers.append(([w[j:j+width] for j in range(0,len(w),width)],b))
            width=len(b)
        assert width==4
    def __call__(self,obs):
        assert len(obs)==20
        d=self.data
        x=list(obs) if not d.get('obs_norm',1) else [max(-10.,min(10.,(float(a)-b)/math.sqrt(c+d['eps']))) for a,b,c in zip(obs,d['obs_mean'],d['obs_var'])]
        for i,(w,b) in enumerate(self.layers):
            x=[bias+sum(v*y for v,y in zip(row,x)) for row,bias in zip(w,b)]
            if i<len(self.layers)-1:x=list(map(math.tanh,x))
        return [max(-1.,min(1.,a)) for a in x]
    def binary(self,path):
        """For sim_runner compiled once with ppo_runtime.hpp. Pass --policy FILE.bin."""
        d=self.data
        with open(path,'wb') as f:
            f.write(struct.pack('<4si',b'PPO1' if d.get('obs_norm',1) else b'PPO2',len(self.layers)))
            f.write(struct.pack('<20f',*d['obs_mean']))
            f.write(struct.pack('<20f',*(1/math.sqrt(v+d['eps']) for v in d['obs_var'])))
            for w,b in self.layers:
                f.write(struct.pack('<ii',len(w[0]),len(b)))
                flat=[a for col in zip(*w) for a in col]
                f.write(struct.pack('<%df'%len(flat),*flat))
                f.write(struct.pack('<%df'%len(b),*b))
    def header(self,path):
        d=self.data
        def emit(k):return 'static constexpr float '+k+'[]={'+','.join(float(v).hex()+'f' for v in d[k])+'};\n'
        s='#pragma once\nnamespace racing { namespace ppo {\n'+emit('obs_mean')+emit('obs_var')
        for i in range(len(self.layers)):s+=emit('W'+str(i))+emit('b'+str(i))
        s+='inline Action infer(const Observation&o){float x[256],y[256];\n'
        if not d.get('obs_norm',1):s+='for(int j=0;j<20;++j)x[j]=o[j];\n'
        else:s+='for(int j=0;j<20;++j)x[j]=std::clamp((o[j]-obs_mean[j])/std::sqrt(obs_var[j]+1e-8f),-10.f,10.f);\n'
        width=20
        for i,(_,b) in enumerate(self.layers):
            out=len(b)
            act='std::tanh(z)' if out!=4 else 'std::clamp(z,-1.f,1.f)'
            s+=f'for(int k=0;k<{out};++k){{float z=b{i}[k];for(int j=0;j<{width};++j)z+=W{i}[k*{width}+j]*x[j];y[k]={act};}}\n'
            s+=f'std::copy(y,y+{out},x);\n'
            width=out
        s+='return {x[0],x[1],x[2],x[3]};}\n}\ninline Actor makeActor(const std::string&){return ppo::infer;}\n}\n'
        Path(path).write_text(s)
load_policy=Policy
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('checkpoint');p.add_argument('--header');p.add_argument('--binary')
    args=p.parse_args()
    actor=Policy(args.checkpoint)
    if args.binary:actor.binary(args.binary)
    elif args.header:actor.header(args.header)
    else:
        import json
        for line in sys.stdin:print(json.dumps(actor(json.loads(line))),flush=True)
