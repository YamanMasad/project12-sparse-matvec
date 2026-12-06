"""Independent transaction-level checks through all official TT pins."""
import json, os, random
from pathlib import Path
import cocotb
from cocotb.triggers import Timer
from host_format import stable_group_coo,sparse_row_packets,golden_coo

class Host:
 def __init__(self,dut):
  self.d=dut;self.cycles=0;self.bytes=0
  self.half_period=int(os.environ.get('PROJECT12_HALF_PERIOD_NS','5'))
  self.lanes=int(os.environ.get('PROJECT12_LANES','1'));self.overlap=False
 async def tick(self,ui=0,data=0,ena=1):
  d=self.d;d.clk.value=0;d.ena.value=ena;d.ui_in.value=ui;d.uio_in.value=data & 255
  await Timer(self.half_period,unit='ns')
  status=int(d.uo_out.value);out=int(d.uio_out.value);oe=int(d.uio_oe.value)
  if self.lanes==2 and os.environ.get('PROJECT12_RUN_NAME')!='gate-routed':
   self.overlap |= int(d.lane_busy.value)==3
  if not ena:assert status==0 and oe==0 and out==0
  if (ui>>5) not in (5,6):assert oe==0,('bus driven during input',ui,oe)
  d.clk.value=1;await Timer(self.half_period,unit='ns');self.cycles+=1
  return status,out,oe
 async def reset(self):
  self.d.rst_n.value=0
  await self.tick();await self.tick();self.d.rst_n.value=1;await self.tick()
 async def byte(self,op,data=0,extra=0,delay=0):
  for _ in range(delay):await self.tick()
  for _ in range(10000):
   status,out,oe=await self.tick((op<<5)|1|extra,data)
   if status&1:
    self.bytes+=1
    return status,out,oe
  raise AssertionError(('input timeout',op,data,int(self.d.uo_out.value)))
 async def configure(self,r,c,e,policy):
  for b in [r,c,e,policy]:await self.byte(1,b)
  await self.tick()
 async def command(self,op,extra=0):return await self.byte(op,0,extra)
 async def row_result(self,expected,rng):
  for _ in range(10000):
   s,_,_=await self.tick()
   if s&64:break
  else:raise AssertionError('row result timeout')
  for _ in range(rng.randrange(5)):
   s,_,_=await self.tick(0)
   assert s&64 and not (s&4)
  # Upper byte cannot be consumed before lower byte.
  s,_,oe=await self.tick((5<<5)|17)
  assert not(s&1) and oe==255
  # Observe both result bytes without consuming, including repeated reads.
  for _ in range(rng.randrange(1,4)):
   s,lo,oe=await self.tick(5<<5)
   assert s&64 and oe==255 and lo==(expected&255)
  _,lo,oe=await self.byte(5)
  assert oe==255 and lo==(expected&255)
  s,_,_=await self.tick((5<<5)|1) # Duplicate low byte is rejected.
  assert not(s&1)
  for _ in range(rng.randrange(3)):
   s,hi,oe=await self.tick((5<<5)|16)
   assert oe==255 and hi==((expected>>8)&255)
  _,hi,oe=await self.byte(5,extra=16)
  assert hi==((expected>>8)&255) and oe==255
  await self.tick() # Full idle edge for turnaround to host write.
 async def counters(self):
  await self.tick()
  parts=[]
  for select in range(4):
   _,out,oe=await self.tick((6<<5)|(select<<1))
   assert oe==255;parts.append(out)
  await self.tick()
  return parts[0]+256*parts[1],parts[2]+256*parts[3]

def sat(x):return max(-32768,min(32767,x))

async def run_matrix(h,r,c,x,rows,policy,estimate,rng,expect_mode=None):
 # rows are stable per-row sequences (column, signed weight), including invalids.
 await h.configure(r,c,estimate,policy)
 start=h.cycles;byte_start=h.bytes
 await h.command(2);s,_,_=await h.tick()
 mode=(s>>4)&1
 if expect_mode is not None:assert mode==expect_mode,(r,c,estimate,policy,mode)
 for value in x:await h.byte(3,value,delay=rng.randrange(2))
 expected=[];error=False
 for seq in rows:
  acc=0
  for col,w in seq:
   if col>=c:error=True
   else:acc=sat(acc+w*x[col])
  expected.append(acc)
 matrix_bytes=0
 for base in range(0,r,h.lanes):
  for row in range(base,min(r,base+h.lanes)):
   seq=rows[row]
   if mode:
    await h.byte(4,len(seq));matrix_bytes+=1
    for col,w in seq:
     await h.byte(4,col,delay=rng.randrange(2));await h.byte(4,w,delay=rng.randrange(2));matrix_bytes+=2
   else:
    assert len(seq)==c and [col for col,_ in seq]==list(range(c))
    for _,w in seq:await h.byte(4,w,delay=rng.randrange(2));matrix_bytes+=1
  for row in range(base,min(r,base+h.lanes)):await h.row_result(expected[row],rng)
 s,_,_=await h.tick()
 assert s&4 and not(s&2),('matrix did not finish',s)
 assert bool(s&8)==error,('error mismatch',s,error)
 elapsed=h.cycles-start
 await h.command(7);await h.tick()
 return {'rows':r,'cols':c,'mode_sparse':mode,'matrix_payload_bytes':matrix_bytes,
         'driver_cycles_start_to_done':elapsed,'accepted_bytes_start_to_done':h.bytes-byte_start-1}

@cocotb.test(skip=os.environ.get('PROJECT12_DENSE_ONLY')=='1')
async def complete_transactions(d):
 rng=random.Random(621120026)
 iw=int(os.environ['PROJECT12_INDEX_W'])
 h=Host(d);d.rst_n.value=1
 await h.reset()
 sparse_ops=dense_ops=0;metrics=[]
 # Every supported matrix shape, both forced modes. Same dense entries/order.
 for r in range(1,9):
  for c in range(1,9):
   x=[rng.randrange(-128,128) for _ in range(c)]
   rows=[[(col,rng.choice([0,0,0,rng.randrange(-128,128)])) for col in range(c)] for _ in range(r)]
   for mode in [0,1]:
    metrics.append(await run_matrix(h,r,c,x,rows,2+mode,sum(w!=0 for seq in rows for _,w in seq),rng,mode))
    if mode:sparse_ops+=1
    else:dense_ops+=1
 assert await h.counters()==(sparse_ops,dense_ops)
 # Stable grouping of arbitrary COO entries, preserving saturation-sensitive order.
 for k in range(24):
  r=rng.randrange(1,9);c=rng.randrange(1,9);x=[rng.randrange(-128,128) for _ in range(c)]
  if k==0:x=[-128]*c
  coo=[(rng.randrange(r),rng.randrange(c),rng.randrange(-128,128)) for _ in range(rng.randrange(65))]
  if k==0:coo=[(0,0,-128),(0,0,-128),(0,0,127)]
  # Compute golden values in original interleaved COO arrival order.
  golden=[0]*r;grouped=[[] for _ in range(r)]
  for row,col,w in coo:
   golden[row]=sat(golden[row]+w*x[col]);grouped[row].append((col,w))
  assert stable_group_coo(r,c,coo)==grouped
  assert golden_coo(r,c,x,coo)==golden
  assert sparse_row_packets(r,c,coo)==[bytes([len(seq)]+[b for col,w in seq for b in (col,w&255)]) for seq in grouped]
  for row,seq in enumerate(grouped):
   acc=0
   for col,w in seq:acc=sat(acc+w*x[col])
   assert acc==golden[row]
  metrics.append(await run_matrix(h,r,c,x,grouped,3,0,rng,1));sparse_ops+=1
 # Completely zero rows and malformed coordinates (including index bit 3).
 await run_matrix(h,8,8,[0]*8,[[] for _ in range(8)],3,0,rng,1);sparse_ops+=1
 await run_matrix(h,1,1,[9],[[(1,4),(0,-3)]],3,0,rng,1);sparse_ops+=1
 if iw==4:
  await run_matrix(h,1,8,[1]*8,[[(15,127),(0,7)]],3,0,rng,1);sparse_ops+=1
 # Metadata-aware automatic selection: strict tie chooses dense.
 for estimate,expected_mode in [(0,1),(27,1),(28,0),(64,0)]:
  rows=[[(c,0) for c in range(8)] for _ in range(8)] if not expected_mode else [[] for _ in range(8)]
  await run_matrix(h,8,8,[1]*8,rows,0,estimate,rng,expected_mode)
  if expected_mode:sparse_ops+=1
  else:dense_ops+=1
 # Eight-sample estimator includes row-header overhead, with a strict threshold.
 for nz,n,expected_mode in [(0,8,1),(3,8,1),(4,8,0),(8,8,0)]:
  await h.command(0,extra=2)
  for j in range(n):await h.byte(0,1 if j<nz else 0)
  rows=[[] for _ in range(8)] if expected_mode else [[(c,0) for c in range(8)] for _ in range(8)]
  await run_matrix(h,8,8,[1]*8,rows,1,0,rng,expected_mode)
  if expected_mode:sparse_ops+=1
  else:dense_ops+=1
 assert await h.counters()==(sparse_ops,dense_ops)
 # Sample threshold boundaries for every C, all possible eight-sample counts.
 for c in range(1,9):
  for nz in range(9):
   await h.command(0,extra=2)
   for j in range(8):await h.byte(0,1 if j<nz else 0)
   expected_mode=int(2*nz*c+8 < 8*c)
   rows=[[]] if expected_mode else [[(col,0) for col in range(c)]]
   await run_matrix(h,1,c,[1]*c,rows,1,0,rng,expected_mode)
   if expected_mode:sparse_ops+=1
   else:dense_ops+=1
 # Missing or excessive samples fail START validation without counting a start.
 for n in [0,7,9]:
  await h.command(0,extra=2)
  for _ in range(n):await h.byte(0,0)
  await h.configure(1,8,0,1);await h.command(2)
  s,_,_=await h.tick();assert s&4 and s&8;await h.command(7)
 await h.command(0,extra=2)
 assert await h.counters()==(sparse_ops,dense_ops)
 # Explicit full-density and zero dense matrices, including saturating extrema.
 for value in [0,127,-128]:
  for mode in [0,1]:
   await run_matrix(h,8,8,[-128]*8,[[(col,value) for col in range(8)] for _ in range(8)],2+mode,64,rng,mode)
   if mode:sparse_ops+=1
   else:dense_ops+=1
 assert await h.counters()==(sparse_ops,dense_ops)
 # Disabled tile accepts no command or byte and never drives the bus.
 await h.tick((1<<5)|1,8,ena=0);await h.tick(6<<5,ena=0);await h.tick()
 # Invalid dimensions complete with error and do not increment counters.
 await h.configure(0,8,0,3);await h.command(2);s,_,_=await h.tick()
 assert s&4 and s&8;await h.command(7)
 assert await h.counters()==(sparse_ops,dense_ops)
 # Invalid row length aborts before starting the engine.
 await h.configure(2,1,0,3);await h.command(2);await h.byte(3,1);await h.byte(4,65)
 s,_,_=await h.tick();assert s&4 and s&8;await h.command(7);sparse_ops+=1
 # Whole-matrix sparse budget is 64, including duplicates.
 await h.configure(2,1,0,3);await h.command(2);await h.byte(3,0);await h.byte(4,64)
 for _ in range(64):await h.byte(4,0);await h.byte(4,1)
 if h.lanes==1:await h.row_result(0,rng)
 await h.byte(4,1)
 s,_,_=await h.tick();assert s&4 and s&8;await h.command(7);sparse_ops+=1
 assert await h.counters()==(sparse_ops,dense_ops)
 # Reserved column bits set sticky packet error.
 await h.configure(1,1,0,3);await h.command(2);await h.byte(3,1);await h.byte(4,1)
 await h.byte(4,128);await h.byte(4,2);await h.row_result(2,rng)
 s,_,_=await h.tick();assert s&4 and s&8;await h.command(7)
 # Reset cancels work in every externally visible phase.
 for phase in ['config','vector','header','index','value','mac','result','done']:
  await h.reset();await h.byte(1,1)
  if phase=='config':continue
  for b in [1,0,3]:await h.byte(1,b)
  await h.command(2)
  if phase=='vector':continue
  await h.byte(3,-128)
  if phase=='header':continue
  await h.byte(4,1)
  if phase=='index':continue
  await h.byte(4,0)
  if phase=='value':continue
  await h.byte(4,-128)
  if phase=='mac':continue
  if phase=='result':
   while not(int(d.uo_out.value)&64):await h.tick()
   continue
  await h.row_result(16384,rng)
 # Explicit final reset demonstrates a partial vector load cannot reuse old x.
 await h.reset();await h.configure(1,2,0,2);await h.command(2);await h.byte(3,99)
 s,_,_=await h.tick((4<<5)|1,1);assert not(s&1)
 await h.byte(3,1);await h.byte(4,0);await h.byte(4,7);await h.row_result(7,rng)
 assert (await h.tick())[0]&4
 # Reserved config bits block START, recover with a full fresh configuration.
 await h.command(7);await h.configure(129,1,0,2)
 s,_,_=await h.tick((2<<5)|1);assert not(s&1) and s&8
 await h.configure(1,1,0,2);await h.command(2);await h.byte(3,1);await h.byte(4,2)
 await h.row_result(2,rng);assert (await h.tick())[0]&4;await h.command(7)
 # Counters wrap at 16 bits (deposit boundary state only in RTL simulation).
 if os.environ.get('PROJECT12_RUN_NAME')!='gate-routed':
  d.sparse_operations.value=65535;d.dense_operations.value=65535
  await h.tick()
  await run_matrix(h,1,1,[1],[[]],3,0,rng,1)
  assert await h.counters()==(0,65535)
  await run_matrix(h,1,1,[1],[[(0,1)]],2,0,rng,0)
  assert await h.counters()==(0,0)
 if h.lanes==2 and int(os.environ['PROJECT12_SERIAL']):assert h.overlap,'two serial MACs never overlapped'
 name=os.environ.get('PROJECT12_RUN_NAME') or f"i{iw}-d{os.environ['PROJECT12_DEPTH']}-l{h.lanes}-s{os.environ['PROJECT12_SERIAL']}"
 Path(f'{name}-transaction-metrics.json').write_text(json.dumps(metrics,indent=2))
 d._log.info('PASS full byte protocol: all 64 shapes in both modes, COO grouping, metadata estimator, counters, errors and reset phases; cycles=%d',h.cycles)

@cocotb.test(skip=os.environ.get('PROJECT12_DENSE_ONLY')!='1')
async def fixed_dense_baseline(d):
 rng=random.Random(621120026);h=Host(d);d.rst_n.value=1;await h.reset()
 count=0
 for r in range(1,9):
  for c in range(1,9):
   x=[rng.randrange(-128,128) for _ in range(c)]
   rows=[[(col,rng.choice([-128,0,127,rng.randrange(-128,128)])) for col in range(c)] for _ in range(r)]
   await run_matrix(h,r,c,x,rows,2,0,rng,0);count+=1
 # Baseline stays dense even if the host requests sparse or supplies no samples.
 for policy in [0,1,2,3]:
  await run_matrix(h,3,2,[-128,127],[[(0,127),(1,-128)] for _ in range(3)],policy,0,rng,0);count+=1
 assert await h.counters()==(0,count)
 if h.lanes==2 and int(os.environ['PROJECT12_SERIAL']):assert h.overlap
 d._log.info('PASS fixed dense-only baseline: all shapes, signed saturation, fixed mode, lanes=%d',h.lanes)
