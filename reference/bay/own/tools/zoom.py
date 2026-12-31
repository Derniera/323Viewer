"""zoom.py out.jpg photo x0 y0 x1 y1 width [gamma] : brightened enlargement of a photo with a ruler in photo pixels"""
import sys; from PIL import Image, ImageDraw, ImageFont; import numpy as np
out,ph,x0,y0,x1,y1,w=sys.argv[1],int(sys.argv[2]),*map(int,sys.argv[3:8]); g=float(sys.argv[8]) if len(sys.argv)>8 else .6
im=Image.open(f'/tmp/claude-1000/s/059416708637/scratchpad/bay/ph/p{ph:02d}.jpg').convert('RGB').crop((x0,y0,x1,y1)); k=w/(x1-x0); im=im.resize((w,int((y1-y0)*k)),Image.LANCZOS)
a=np.asarray(im,float)/255; a=a**g; im=Image.fromarray((np.clip(a,0,1)*255).astype(np.uint8)); d=ImageDraw.Draw(im); F=ImageFont.load_default(13); st=50 if (x1-x0)<=900 else 100
for x in range((x0//st+1)*st,x1,st): X=(x-x0)*k; d.line([(X,0),(X,im.height)],fill=(0,190,190),width=1); d.text((X+2,1),str(x),fill=(255,255,0),font=F,stroke_width=1,stroke_fill=(0,0,0))
for y in range((y0//st+1)*st,y1,st): Y=(y-y0)*k; d.line([(0,Y),(im.width,Y)],fill=(0,190,190),width=1); d.text((2,Y+1),str(y),fill=(255,150,0),font=F,stroke_width=1,stroke_fill=(0,0,0))
im.save(out,quality=88); print(im.size,round(k,2))
