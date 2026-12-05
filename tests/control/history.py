"""Feed causally observable fields from an existing V1 telemetry export."""
import csv
import math
from pathlib import Path
import subprocess
import sys

def rows(directory, group):
    with (directory / 'data' / (group+'.csv')).open() as stream:
        return list(csv.DictReader(stream))

def main():
    directory=Path(sys.argv[2])
    sources=[rows(directory,k) for k in ('imu','legs','motor_shs')]
    start=(max(int(s[0]['timestamp_us']) for s in sources)+1999)//2000*2000
    end=min(int(s[-1]['timestamp_us']) for s in sources)
    indices=[0,0,0]
    motor={}
    axes=[leg+'_'+joint for leg in ('LF','RF','LB','RB') for joint in ('hip','knee')]
    with subprocess.Popen([sys.argv[1]],stdin=subprocess.PIPE,text=True) as proc:
        for time in range(start,end,2000):
            for k,data in enumerate(sources):
                while indices[k]+1<len(data) and int(data[indices[k]+1]['timestamp_us'])<=time:
                    indices[k]+=1
            imu,legs,shs=[s[i] for s,i in zip(sources,indices)]
            values=[time,legs['zeroed'],legs['zero_seq'],imu['count'],imu['timestamp_us'],imu['ok'],
                    imu['roll'],imu['pitch']]
            for key in 'xyz':
                values.extend([imu['gyro.'+key],imu['acc.'+key]])
            for a in axes:
                good=shs['phase.'+a]=='4' and shs['rotor_valid.'+a]=='1'
                seq=int(shs['fb.encoder_rx_count.'+a])
                old=motor.get(a)
                if old is None or old[:2]!=(seq,good):
                    motor[a]=(seq,good,int(shs['timestamp_us']))
                values.extend([int(good),motor[a][2],seq,
                               math.tau*float(shs['fb.pos.'+a]),math.tau*float(shs['fb.vel.'+a]),
                               math.tau*float(legs['zero_pos0.'+a])])
            print(*values,file=proc.stdin)
        proc.stdin.close()
        if proc.wait():
            raise SystemExit(proc.returncode)

if __name__=='__main__':
    main()
