from pptx import Presentation
p=Presentation('VIO_exposure_slides.pptx');L=p.slides._sldIdLst
for i,e in reversed(list(enumerate(L))):
    if i!=7:p.part.drop_rel(e.rId);L.remove(e)
p.save('slide8_fixed.pptx')
