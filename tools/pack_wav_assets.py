#!/usr/bin/env python3
"""Rebuild embedded ESP clips from tools/espwav (requires numpy, scipy; audioop-lts on Python 3.13+)."""
from pathlib import Path
import struct,wave,math,audioop,argparse
import numpy as np
from scipy.signal import resample_poly
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source',type=Path,default=Path(__file__).resolve().parent/'espwav')
parser.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'main/wav_assets.bin')
args=parser.parse_args();root=args.source.parent
# Source files are read only; no originals or partitions are changed.
# Keep existing asset IDs stable; slots 1, 3, 4, 6 and 7 remain empty.
assets=[(2,'dtmf_melody.wav'),(5,'selfcheck_success.wav'),(8,'Guitar.wav'),(9,'node_search_start.wav'),(10,'node_search_error.wav')]
assets += [(11,'node_search_finish.wav')]
assets += [(11+level,'volume_'+str(level)+'.wav') for level in range(1,6)]
slot_count=16
entries=[bytes(32) for _ in range(slot_count)];chunks=[];offset=16+32*slot_count
for ident,name in assets:
 with wave.open(str(args.source/name),'rb') as w:
  rate=w.getframerate();channels=w.getnchannels();assert w.getsampwidth()==2
  pcm=np.frombuffer(w.readframes(w.getnframes()),dtype='<i2').astype(np.int32).reshape(-1,channels).mean(axis=1)
 codec=0
 if ident==8 or 12<=ident<=16:
  g=math.gcd(rate,16000);pcm=resample_poly(pcm,16000//g,rate//g);rate=16000;codec=1
 pcm=np.clip(np.rint(pcm),-32768,32767).astype('<i2');count=len(pcm)
 if codec:
  if count%2:pcm=np.append(pcm,np.int16(0))
  raw,_=audioop.lin2adpcm(pcm.tobytes(),2,None)
  ar=np.frombuffer(raw,dtype=np.uint8);raw=((ar>>4)|((ar&15)<<4)).tobytes()
 else:raw=pcm.tobytes()
 entries[ident-1]=struct.pack('<8I',ident,codec,rate,count,offset,len(raw),0,0);chunks.append(raw);offset+=len(raw)
 print(name,'codec=',codec,'rate=',rate,'samples=',count,'bytes=',len(raw),'ms=',math.ceil(count*1000/rate))
blob=b'HJWV'+struct.pack('<3I',1,slot_count,offset)+b''.join(entries)+b''.join(chunks)
args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_bytes(blob)
print('Wrote',args.output,len(blob),'bytes')
