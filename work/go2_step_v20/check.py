from score import *
for p in sorted((out/'raw').glob('up*'))[:2]:
 b,f,stop=load(p)
 print(p.stem)
 for i in [399,700,760,820,930,1050,1200,-1]:
  print(i,b[i,:3].round(3),f[i,:,0].round(3),f[i,:,2].round(3))
 print('foot max',f[540:700,:,2].max(axis=0),'z',b[540:700,2].mean())
