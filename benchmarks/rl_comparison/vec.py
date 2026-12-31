import ctypes as C, numpy as np
lib=C.CDLL('./libvec_racing.so')
P,I,F=C.c_void_p,C.c_int,C.c_float
lib.create.argtypes=[C.c_char_p,I,I,I,I,P]
lib.create.restype=P
lib.train_reset.argtypes=[P,P,I,F,I]
lib.reset_counts.argtypes=[P,P]
lib.train_reset.restype=lib.reset_counts.restype=None
lib.destroy.argtypes=[P]
lib.step.argtypes=[P]*7+[I,I]
lib.gae.argtypes=[I,I,F,F,P,P,P,P]
lib.gae.restype=lib.step.restype=lib.destroy.restype=None
def ptr(x):return x.ctypes.data if x is not None else None
class Vec:
 def __init__(self,n=192,single=-1,dense=True,threads=6,path='public.json'):
  self.n=n
  self.obs=np.empty((n,20),np.float32)
  self.obj=lib.create(path.encode(),n,single,dense,threads,ptr(self.obs))
  self.r=np.zeros(n,np.float32)
  self.reason=np.zeros(n,np.int32)
  self.passed=np.zeros(n,np.int32)
 def step(self,actions,reset=True,state=None,active=None):
  assert actions.dtype==np.float32 and actions.flags.c_contiguous and actions.shape==(self.n,4)
  lib.step(self.obj,ptr(actions),ptr(self.obs),ptr(self.r),ptr(self.reason),ptr(self.passed),ptr(state),reset,active or self.n)
 def __del__(self):
  if getattr(self,'obj',None):lib.destroy(self.obj)
