def build(op, s=0):
    return 0xE << 28 | 0b00 << 26 | 1 << 25 | op << 21 | s << 20 | 0 << 16 | 0 << 12 | 0 << 8 | 1
ops = {'AND':0, 'EOR':1, 'SUB':2, 'RSB':3, 'ADD':4, 'ADC':5, 'SBC':6, 'RSC':7,
       'TST':8, 'TEQ':9, 'CMP':10, 'CMN':11, 'ORR':12, 'MOV':13, 'BIC':14, 'MVN':15}
for n, o in ops.items():
    print(f'{n:5s} = 0x{build(o):08x}, {n}S = 0x{build(o,1):08x}')
