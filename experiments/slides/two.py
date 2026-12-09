from pptx import Presentation
p=Presentation('VIO_exposure_slides_gif.pptx');L=p.slides._sldIdLst
for i,e in reversed(list(enumerate(L))):
    if i not in(11,13):p.part.drop_rel(e.rId);L.remove(e)
p.save('analysis_2slides.pptx')
import zipfile,re,os  # python-pptx lists the jpgs as image/jpg overrides; declare them as a normal jpeg default
with zipfile.ZipFile('analysis_2slides.pptx') as a,zipfile.ZipFile('t.pptx','w',zipfile.ZIP_DEFLATED) as b:
    for i in a.namelist():
        d=a.read(i)
        if i=='[Content_Types].xml':
            d,n=re.subn(rb'<Override PartName="/ppt/media/[^"]*\.jpg"[^>]*/>',b'',d);assert n==2;d=d.replace(b'<Default ',b'<Default Extension="jpg" ContentType="image/jpeg"/><Default ',1)
        b.writestr(i,d)
os.replace('t.pptx','analysis_2slides.pptx')
