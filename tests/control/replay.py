"""Replay the complete S04 corpus using only the Python standard library."""
import ast
import csv
import ctypes as C
import math
import struct
import sys
import zipfile
from pathlib import Path

F = C.c_float
U = C.c_uint32
class Input(C.Structure):
    _fields_ = [('px', F*36), ('ax', F*48), ('g', F*8), ('lo', F*24),
                ('hi', F*24), ('lm', U), ('hm', U), ('tick', U)]
class Output(C.Structure):
    _fields_ = [('x', F*8), ('primal', F), ('dual', F), ('iters', U), ('tick', U),
                ('time', U), ('native', C.c_int32), ('status', C.c_uint8), ('flags', C.c_uint8)]
class Workspace(C.Structure):
    _fields_ = [('iterations', C.c_uint), ('cold', C.c_uint8)]

def load(path):
    arrays = {}
    with zipfile.ZipFile(path) as archive:
        for name in archive.namelist():
            data = archive.read(name)
            assert data[:8] == b'\x93NUMPY\x01\x00'
            size, = struct.unpack_from('<H', data, 8)
            meta = ast.literal_eval(data[10:10+size].decode())
            assert not meta['fortran_order']
            fmt = meta['descr']
            count = math.prod(meta['shape'])
            if fmt.startswith('<U'):
                width = 4*int(fmt[2:])
                items = [data[i:i+width].decode('utf-32-le').rstrip('\x00')
                         for i in range(10+size,len(data),width)]
            elif fmt in ('<f8','<f4','<i8','<i4','|b1'):
                items = struct.unpack_from('<'+str(count)+dict(
                    [('<f8','d'),('<f4','f'),('<i8','q'),('<i4','i'),('|b1','?')])[fmt],data,10+size)
            else:
                continue
            assert len(items)==count
            width = math.prod(meta['shape'][1:])
            arrays[name[:-4]] = [items[i:i+width] for i in range(0,count,width)]
    return arrays

def convert(data, i, tick):
    h,a,g,lo,hi = [data[k][i] for k in ('H','A','g','l','u')]
    H = [h[r*8+c] for c in range(8) for r in range(c+1)]
    A = [a[r*8+c] for c in range(8) for r in range(c//2*6,c//2*6+6)]
    assert all(a[r*8+c]==0 for r in range(24) for c in range(8) if r//6!=c//2)
    masks = [sum(1<<r for r,value in enumerate(v) if value!=inf)
             for v,inf in ((lo,-math.inf),(hi,math.inf))]
    fields = [[0 if value==inf else value for value in v]
              for v,inf in ((lo,-math.inf),(hi,math.inf))]
    return Input((F*36)(*H),(F*48)(*A),(F*8)(*g),
                 (F*24)(*fields[0]),(F*24)(*fields[1]),*masks,tick)

def main():
    lib=C.CDLL(str(Path(sys.argv[1]).resolve()))
    solve=lib.ctrl_osqp_solve
    solve.argtypes=[C.POINTER(Workspace),C.POINTER(Input),C.POINTER(F),C.POINTER(Output)]
    state=Workspace(4000,1)
    def step(p):
        o=Output()
        assert solve(C.byref(state),C.byref(p),None,C.byref(o))==0 and o.tick==p.tick
        if o.status!=1:
            assert not any(o.x) and not o.flags&1 and state.cold
        return o
    rows=[]
    stand=None
    for path in sorted((Path(__file__).parent/'corpus').glob('*.npz')):
        data=load(path)
        last=None
        for i,(case,) in enumerate(data['case']):
            if case!=last:
                state.cold=1
                last=case
            expected=data.get('class')
            expected=expected[i][0] if expected else 'feas'
            p=convert(data,i,len(rows))
            o=step(p)
            assert o.status=={'feas':1,'infeas':4,'invalid':6}[expected], (case,i,o.status,o.native)
            max_force=max_torque=gap=0
            if expected=='feas':
                if case=='stand':
                    stand=p
                x=list(o.x)
                for r,(lo,hi) in enumerate(zip(data['l'][i],data['u'][i])):
                    z=sum(data['A'][i][8*r+j]*x[j] for j in range(8))
                    v=max(0.,lo-z,z-hi)
                    if r%6<4:
                        max_force=max(max_force,v)
                    else:
                        max_torque=max(max_torque,v)
                assert max_force<=.003 and max_torque<=.0005
                if 'x_ref' in data:
                    def obj(y):
                        return sum(y[j]*(data['g'][i][j]+0.5*sum(
                            data['H'][i][8*j+k]*y[k] for k in range(8))) for j in range(8))
                    gap=abs(obj(x)-obj(data['x_ref'][i]))
                    assert gap<=.001
            rows.append((path.name,i,case,expected,o.status,o.iters,max_force,max_torque,gap))
    assert len(rows)==242 and sum(r[4]==1 for r in rows)==240 and stand is not None
    state.cold=1
    state.iterations=1
    assert step(stand).status==3
    state.iterations=4000
    assert step(stand).status==1
    lib.sq_test_inject_vector_failure_once()
    assert step(stand).status==7
    assert step(stand).status==1
    lib.sq_test_inject_matrix_failure_once()
    assert step(stand).status==7
    assert step(stand).status==1
    with open(sys.argv[2],'w',newline='') as f:
        w=csv.writer(f)
        w.writerow(('corpus','index','case','expected','status','iterations','force_N','torque_Nm','objective_gap'))
        w.writerows(rows)
    print('242 frames, 240 solved, invalid/infeasible rejected; iterator limit and partial matrix and vector update recovery passed.')
    print('Peak iterations',max(row[5] for row in rows))
if __name__=='__main__':
    main()
