from decoder import decode, Events
import cantools
from make_dbc import generate

for mode, content in generate():
  db = cantools.database.load_string(content, database_format='dbc', strict=True)
  assert len(db.messages) == 40
  for x in [0, 1, 4095, 4096, 8191, 8192, 16383]:
    data = ((x << 64) | (x << 192)).to_bytes(32,'little')
    vals = db.decode_message(0x180, data)
    for r in decode(1,0x180,data):
      name = 'S'+str(r['slot'])
      value = vals[name+'_X_'+mode]
      if mode=='direction' and vals[name+'_FLAG']:
        value *= -1
      assert abs(value-r[mode+'_m']) < 1e-6
e = Events()
assert not e.update(1,384,dict(quality=1,object_id=1,x_m=1))
assert e.update(30000001,385,dict(quality=1,object_id=1,x_m=0))=='NEAR_ZERO'
assert e.update(1,442,dict(left=1,right=0))=='BCW_CHANGE'
print('OK')
