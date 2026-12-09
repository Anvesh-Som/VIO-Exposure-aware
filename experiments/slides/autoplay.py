# add PowerPoint autoplay + loop timing to every video slide; drop directory entries
import zipfile,re
P='''<p:timing><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst><p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst><p:par><p:cTn id="3" fill="hold"><p:stCondLst><p:cond delay="indefinite"/><p:cond evt="onBegin" delay="0"><p:tn val="2"/></p:cond></p:stCondLst><p:childTnLst><p:par><p:cTn id="4" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst><p:par><p:cTn id="5" presetID="1" presetClass="mediacall" presetSubtype="0" fill="hold" nodeType="afterEffect"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst><p:cmd type="call" cmd="playFrom(0.0)"><p:cBhvr><p:cTn id="6" dur="DUR" fill="hold"/><p:tgtEl><p:spTgt spid="ID"/></p:tgtEl></p:cBhvr></p:cmd></p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst><p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq><p:video><p:cMediaNode vol="80000"><p:cTn id="7" repeatCount="indefinite" fill="hold" display="0"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst></p:cTn><p:tgtEl><p:spTgt spid="ID"/></p:tgtEl></p:cMediaNode></p:video></p:childTnLst></p:cTn></p:par></p:tnLst></p:timing>'''
DUR={'title':8000,'circles':16000,'run':13500};n=0
with zipfile.ZipFile('deck.pptx') as a,zipfile.ZipFile('VIO_exposure_slides.pptx','w',zipfile.ZIP_DEFLATED) as b:
    for i in a.namelist():
        if i.endswith('/'):continue
        d=a.read(i)
        if re.fullmatch(r'ppt/slides/slide\d+\.xml',i) and b'<a:videoFile' in d:
            x=d.decode();pic=next(p for p in re.findall(r'<p:pic>.*?</p:pic>',x,re.S) if 'videoFile' in p);k,name=re.search(r'<p:cNvPr id="(\d+)" name="video (\w+)"',pic).groups()
            x=x.replace(f'<p:cNvPr id="{k}" name="video {name}"',f'<p:cNvPr id="900" name="video {name}"');k='900'  # pptxgenjs ids collide
            assert x.count('id="900"')==1 and x.count('</p:clrMapOvr>')==1
            d=x.replace('</p:clrMapOvr>','</p:clrMapOvr>'+P.replace('ID',k).replace('DUR',str(DUR[name]))).encode();n+=1
        b.writestr(i,d)
assert n==3
