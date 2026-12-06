"""Pure host-side conversion and independent arithmetic for the new format."""
def sat16(value):return max(-32768,min(32767,value))

def stable_group_coo(rows,columns,entries):
 if not(1<=rows<=8 and 1<=columns<=8):raise ValueError('dimensions must be 1..8')
 entries=list(entries)
 if len(entries)>64:raise ValueError('at most 64 sparse entries')
 grouped=[[] for _ in range(rows)]
 for row,column,value in entries:
  if not(0<=row<rows and 0<=column<columns and -128<=value<=127):
   raise ValueError('invalid COO coordinate or signed INT8 value')
  grouped[row].append((column,value))
 return grouped

def sparse_row_packets(rows,columns,entries):
 return [bytes([len(row)]+[b for col,value in row for b in (col,value&255)])
         for row in stable_group_coo(rows,columns,entries)]

def golden_coo(rows,columns,vector,entries):
 if len(vector)!=columns or any(not(-128<=x<=127) for x in vector):
  raise ValueError('invalid INT8 vector')
 entries=list(entries);stable_group_coo(rows,columns,entries)
 y=[0]*rows
 for row,col,value in entries:y[row]=sat16(y[row]+value*vector[col])
 return y
