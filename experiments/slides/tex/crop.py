import sys,glob
from PIL import Image
for f in glob.glob('../media/eq_*.png'):
    i=Image.open(f);b=i.getchannel('A').getbbox();i=i.crop((b[0]-8,b[1]-8,b[2]+8,b[3]+8));i.save(f);print(f,i.size)
