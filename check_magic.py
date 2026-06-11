import struct

with open('basic', 'rb') as f:
    data = f.read()

size = len(data)
print(f'File size: {size} bytes')
print(f'  / 512  = {size/512} sectors')
print(f'  / 4096 = {size/4096} tracks (8 spt)')
print(f'  / 4608 = {size/4608} tracks (9 spt)')

f2 = open('basic', 'rb')
f2.seek(0x3f8)
magic = struct.unpack('>I', f2.read(4))[0]
f2.seek(0x200)
s_isize = struct.unpack('>H', f2.read(2))[0]
f2.seek(0x204)
s_fsize = struct.unpack('>I', f2.read(4))[0]
f2.close()

print(f'magic:   {magic:#010x}')
print(f's_isize: {s_isize}')
print(f's_fsize: {s_fsize} blocks')