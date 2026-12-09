const pptxgen=require("pptxgenjs"),fs=require("fs"),{applyTheme}=require(process.env.SK+"/scripts/apply_theme.js");
const pres=new pptxgen();pres.layout="LAYOUT_WIDE";pres.title="Training-free exposure-aware VIO";
const THEME={name:"VIO",headFontFace:"Calibri",bodyFontFace:"Calibri",colors:{dk1:"222222",lt1:"FFFFFF",dk2:"5A5A5A",lt2:"F0F0F0",accent1:"1B7F8C",accent2:"F28C28",accent3:"9A9A9A",accent4:"BFE3E7",accent5:"FBD9B5",accent6:"D0D0D0",hlink:"1B7F8C",folHlink:"5A5A5A"}};
pres.theme={headFontFace:"Calibri",bodyFontFace:"Calibri"};
const C=pres.SchemeColor,S=pres.shapes,INK=C.text1,MUT=C.text2,WH=C.background1,BOX=C.background2,TEAL=C.accent1,OR=C.accent2,GR=C.accent3,LT=C.accent4;
pres.defineSlideMaster({title:"COVER",background:{color:"FFFFFF"},objects:[
 {placeholder:{options:{name:"title",type:"title",x:.8,y:2.2,w:5.4,h:1.9,fontSize:44,bold:true,color:INK,align:"left",valign:"bottom",margin:0},text:""}},
 {placeholder:{options:{name:"sub",type:"body",x:.8,y:4.3,w:5.2,h:1,fontSize:22,color:MUT,align:"left",valign:"top",margin:0},text:""}}]});
pres.defineSlideMaster({title:"MAIN",background:{color:"FFFFFF"},objects:[
 {placeholder:{options:{name:"title",type:"title",x:.7,y:.4,w:11.9,h:.9,fontSize:34,bold:true,color:INK,align:"left",valign:"middle",margin:0},text:""}}],
 slideNumber:{x:12.3,y:6.95,w:.5,h:.3,fontSize:11,color:GR,align:"right"}});
let s;const M=__dirname+"/media/";
const slide=(t,notes)=>{s=pres.addSlide({masterName:"MAIN"});s.addText(t,{placeholder:"title"});s.addNotes(notes)};
const T=(t,x,y,w,o={})=>s.addText(t,{isTextBox:true,x,y,w,h:.5,fontSize:22,color:INK,align:"center",valign:"middle",margin:0,...o});
const foot=t=>T(t,.7,6.9,11.3,{h:.35,fontSize:12,color:MUT,align:"left"});
const pic=(n,x,y,w,h,alt)=>s.addImage({path:M+n,x,y,w,h:h||w,altText:alt||n});
const vid=(n,x,y,w,h)=>s.addMedia({type:"video",path:M+n+".mp4",cover:"image/png;base64,"+fs.readFileSync(M+n+".png","base64"),x,y,w,h,objectName:"video "+n});
const dot=(x,y,r,o)=>s.addShape(S.OVAL,{x:x-r,y:y-r,w:2*r,h:2*r,...o});
const box=(x,y,w,h,c=BOX)=>s.addShape(S.ROUNDED_RECTANGLE,{x,y,w,h,rectRadius:.15,fill:{color:c}});
const arrow=(x,y,w)=>s.addShape(S.LINE,{x,y,w,h:0,line:{color:INK,width:2.25,endArrowType:"triangle"}});
function clock(x,y,r){dot(x,y,r,{fill:{color:WH},line:{color:INK,width:3}});s.addShape(S.PIE,{x:x-r*.8,y:y-r*.8,w:r*1.6,h:r*1.6,angleRange:[270,350],fill:{color:OR}});dot(x,y,r*.09,{fill:{color:INK}});s.addShape(S.ROUNDED_RECTANGLE,{x:x-r*.15,y:y-r*1.28,w:r*.3,h:r*.24,rectRadius:.02,fill:{color:INK}})}
function cam(x,y,u){s.addShape(S.ROUNDED_RECTANGLE,{x:x-u*.28,y:y-u*.72,w:u*.56,h:u*.3,rectRadius:.04,fill:{color:OR}});s.addShape(S.ROUNDED_RECTANGLE,{x:x-u*.85,y:y-u*.52,w:u*1.7,h:u*1.1,rectRadius:.1,fill:{color:OR}});dot(x,y+u*.03,u*.38,{fill:{color:WH}});dot(x,y+u*.03,u*.25,{fill:{color:INK}})}
function spin(x,y,r){s.addShape(S.ARC,{x:x-r,y:y-r,w:2*r,h:2*r,angleRange:[205,335],line:{color:TEAL,width:4,endArrowType:"triangle"}})}

// 1
s=pres.addSlide({masterName:"COVER"});s.addText("Trust Every Point by Its Blur",{placeholder:"title"});s.addText("Training-free, exposure-aware visual-inertial odometry",{placeholder:"sub"});vid("title",6.7,.75,6,6);
s.addNotes("A camera and an IMU estimate where we are. This is what the camera sees when it is shaken by hand (TUM-VIE, mocap-shake2).");
// 2
slide("Fast motion blurs the points that VIO relies on","Same poster, same runner, 0.35 seconds apart (TUM-VIE, running-hard). VIO follows small corners from photo to photo. On the right the corners are smeared.");
pic("sharp.jpg",1.3,1.5,4.7,0,"Sharp photo of a corridor poster");pic("blur.jpg",7.33,1.5,4.7,0,"The same poster blurred");arrow(6.2,3.85,.93);T("Sharp",1.3,6.3,4.7);T("0.35 s later",7.33,6.3,4.7);
// 3
slide("The more blur, the more points a standard filter discards","A standard filter gives every point the same error circle, then discards tracks that disagree with its own guess. The chart is measured on mocap-shake (one baseline run, 3757 tracks). mocap-shake2 shows the same trend: 12, 22, 28, 30 percent. This is a correlation: fast motion also makes tracking harder.");
{const ys=[2.25,3.0,3.75,4.5,5.25];ys.forEach((y,i)=>{const bad=i==1||i==3||i==4;dot(1.35,y,.25,{fill:{color:WH},line:{color:GR,width:2}});dot(1.35,y,.09,{fill:{color:INK}});arrow(1.8,y,.75);
 if(!bad){arrow(4.35,y,.6);dot(5.3,y,.16,{fill:{color:TEAL}})}else T("×",4.45,y-.3,.5,{h:.6,fontSize:34,bold:true,color:OR})});
 box(2.7,1.85,1.5,3.8);T("Same rule for all",2.8,3.2,1.3,{h:1.1,fontSize:20});T("Points",.85,5.9,1.0,{fontSize:20});T("Kept",4.8,5.9,1.0,{fontSize:20})}
const ax={catAxisLabelColor:"222222",catAxisLabelFontFace:"+mn-lt",valAxisHidden:true,valGridLine:{style:"none"},catGridLine:{style:"none"},showLegend:false,showValue:true,dataLabelColor:"222222",dataLabelFontFace:"+mn-lt",catAxisLabelFontSize:18,dataLabelFontSize:18,dataLabelPosition:"outEnd"};
T("Discarded tracks",6.6,1.5,6,{fontSize:20,color:MUT});
s.addChart(pres.charts.BAR,[{name:"Discarded tracks",labels:["0–2","2–6","6–13","> 13"],values:[.062,.120,.170,.241]}],{...ax,x:6.6,y:2,w:6,h:4.2,chartColors:[OR],barGapWidthPct:60,dataLabelFormatCode:"0%",valAxisMinVal:0,valAxisMaxVal:.28,altText:"Share of discarded tracks by smear length"});
T("Smear length (pixels)",6.6,6.2,6,{fontSize:20,color:MUT});
// 4
slide("Exposure time and rotation tell us how long each smear is","Key idea. While the shutter is open, the camera rotates. The exposure time comes with every photo and the gyro measures the rotation, so the smear of every point follows from geometry. No network and no look at the image.");
box(.9,1.8,3.3,3.3);box(5.0,1.8,3.3,3.3);box(9.1,1.8,3.3,3.3);clock(2.55,3.55,.95);cam(6.65,3.75,.95);spin(6.65,3.75,1.45);
s.addShape(S.LINE,{x:9.75,y:2.75,w:2,h:1.4,flipV:true,line:{color:LT,width:26}});dot(9.75,4.15,.18,{fill:{color:TEAL}});dot(11.75,2.75,.18,{fill:{color:TEAL}});
T("×",4.2,3.1,.8,{h:.7,fontSize:44});T("=",8.3,3.1,.8,{h:.7,fontSize:44});T("Exposure time",.9,5.2,3.3);T("Rotation (gyro)",5,5.2,3.3);T("Smear",9.1,5.2,3.3);
T("No training.  No image analysis.",.9,6.1,11.5,{fontSize:26,bold:true,color:TEAL});
// 5
slide("Pipeline: predict the smear, then decide how much to trust","Inputs are the photo, its exposure time and the gyro. One: predict the smear of every point. Two: turn it into an error circle. Three: weigh each track by how well it fits, instead of a yes/no check. The rest is a standard filter (OpenVINS).");
{const X=[.55,3.1,5.65,8.2,10.75],w=2.05,y=2.85;X.forEach((x,i)=>{box(x,y,w,w);if(i)arrow(x-.45,y+w/2,.4)});
 const c=i=>X[i]+w/2,m=y+w/2;cam(c(0),m-.28,.55);clock(c(0)-.45,m+.62,.23);s.addShape(S.ARC,{x:c(0)+.2,y:m+.4,w:.5,h:.5,angleRange:[180,90],line:{color:TEAL,width:3,endArrowType:"triangle"}});
 pic("lamp1_pred.jpg",X[1]+.15,y+.15,w-.3,0,"Predicted smear on a lamp");
 [[-.5,-.4,.13],[.4,-.45,.22],[-.35,.45,.36],[.5,.35,.3]].forEach(([a,b,r])=>{dot(c(2)+a,m+b,r,{fill:{color:r>.25?C.accent5:LT},line:{color:r>.25?OR:TEAL,width:2}});dot(c(2)+a,m+b,.05,{fill:{color:INK}})});
 [0,20,45,65,82].forEach((t,i)=>s.addShape(S.RECTANGLE,{x:X[3]+.27+i*.32,y:m+.65-[1.3,1.05,.75,.45,.25][i],w:.24,h:[1.3,1.05,.75,.45,.25][i],fill:{color:TEAL}}));
 s.addShape(S.CUSTOM_GEOMETRY,{x:X[4]+.3,y:y+.4,w:1.45,h:1.25,line:{color:TEAL,width:4},points:[{x:0,y:1.2,moveTo:true},{x:.5,y:.15,curve:{type:"cubic",x1:.1,y1:.3,x2:.25,y2:.1}},{x:1.4,y:.1,curve:{type:"cubic",x1:.9,y1:.25,x2:.9,y2:1.5}}]});dot(X[4]+1.7,y+.5,.12,{fill:{color:OR}});
 ["Camera + IMU","Predict smear","Size error circle","Weigh tracks","Trajectory"].forEach((t,i)=>T(t,X[i]-.2,y+w+.15,w+.4,{fontSize:20}));
 s.addShape(S.ROUNDED_RECTANGLE,{x:X[1]-.22,y:y-.75,w:X[3]+w-X[1]+.44,h:w+1.65,rectRadius:.15,line:{color:TEAL,width:2,dashType:"dash"}});T("Ours",X[1],y-.62,X[3]+w-X[1],{fontSize:22,bold:true,color:TEAL})}
// 6
slide("The predicted smear matches the real one","Three lamps in shaky photos. The orange line uses only the gyro and the exposure time; it never looks at the photo. Predicted lengths: 9, 18 and 31 pixels. Only rotation is modelled, so small differences remain.");
T("Photo",.8,2.5,2.2,{fontSize:24});T("Our prediction",.7,5.25,2.4,{fontSize:24,color:OR,bold:true});
[0,1,2].forEach(i=>{const x=3.5+i*3;pic(`lamp${i}_photo.jpg`,x,1.5,2.5,0,"Lamp smeared by motion");pic(`lamp${i}_pred.jpg`,x,4.25,2.5,0,"Same lamp with the predicted smear")});
// 7
slide("Blurred points count less instead of being thrown out","Left: our error circles on the real video at half speed; circles are enlarged for display, orange means a smear above 6 pixels. Right: a standard filter uses a track fully or not at all. Ours lowers the weight smoothly as a track disagrees (Student-t weights, no hard check).");
vid("circles",.9,1.5,5,5);dot(1.75,6.75,.09,{line:{color:TEAL,width:2}});T("Sharp",1.95,6.5,.9,{fontSize:18,align:"left"});dot(3.65,6.75,.16,{line:{color:OR,width:2}});T("Blurred",3.95,6.5,1.2,{fontSize:18,align:"left"});
{const X=[7.3,8.35,9.4,10.45,11.5];T("Standard: in or out",6.9,1.7,5.2,{fontSize:24});T("Ours: trust fades",6.9,4.0,5.2,{fontSize:24,bold:true,color:TEAL});
 X.forEach((x,i)=>{if(i<3)dot(x,2.85,.36,{fill:{color:GR}});else T("×",x-.4,2.45,.8,{h:.8,fontSize:44,bold:true,color:OR});dot(x,5.15,[.4,.34,.27,.19,.12][i],{fill:{color:TEAL}})});arrow(7,6.05,4.8);T("Disagreement with the filter",6.9,6.15,5.2,{fontSize:18,color:MUT})}
// 8
slide("After a 120 m run, position error drops from 3.1 m to 0.9 m","Run out of the lab, down the corridor and back (5x speed, TUM-VIE running-easy, start image 22). Paths are aligned at the start. True position is only measured in the lab, so the lower panel shows the return. 3.1 m and 0.9 m are mean errors after the return, for this run. All 8 starts improve.");
vid("run",.7,1.5,11.93,4.77);
[["Baseline",GR,3.6],["Ours",TEAL,6.1],["Ground truth",OR,8.1]].forEach(([t,c,x])=>{dot(x,6.6,.11,{fill:{color:c}});T(t,x+.25,6.35,1.8,{fontSize:20,align:"left"})});
foot("One run of running-easy, 5x speed. Mean error after returning to the lab.");
// 9
slide("Error is lower on 10 of 12 sequences, by up to 68%","Change in position error (RMSE) against OpenVINS with the same IMU settings. Mean of 8 start points per sequence, median for shake2 because one baseline run diverges. Worse on 1d-trans (+2%) and skate-easy (+7%). bike-easy is not shown: every method diverges there.");
{const D=[["running-easy",47.81/147.181],["slide",20.879/34.462],["running-hard",58.343/78.05],["desk",.798/1.04],["skate-hard",23.05/27.643],["desk2",.42/.49],["shake2",9.277/9.993],["6dof",.414/.442],["shake",2.633/2.805],["3d-trans",.568/.604],["1d-trans",.396/.39],["skate-easy",27.483/25.594]];
 s.addChart(pres.charts.BAR,[{name:"Change in position error",labels:D.map(d=>d[0]),values:D.map(d=>+(d[1]-1).toFixed(4))}],{...ax,x:.7,y:1.4,w:11.9,h:5.3,barGapWidthPct:45,chartColors:["1B7F8C"],invertedColors:["1B7F8C"],dataLabelFormatCode:"+0%;-0%",catAxisLabelPos:"high",catAxisLabelFontSize:14,valAxisMinVal:-.8,valAxisMaxVal:.2,altText:"Change in position error per sequence"});
 foot("Position RMSE vs. OpenVINS, 8 runs per sequence (mean; shake2: median). bike-easy not shown: all methods diverge.")}
// 10
slide("On running, exposure and soft weighting work best together","Ablation on the two running sequences, mean of 8 starts, cm. Exposure only: error circle from the smear, hard check kept (the team's isotropic rule). Soft weights only: constant error circle. Ours beats soft weights only in 8 of 8 starts on both sequences; on running-hard the gain is small.");
[["running-easy",[147.18,53.0,53.0,47.8],.7,170],["running-hard",[78.05,68.1,59.09,58.34],6.9,170]].forEach(([n,v,x,mx])=>{T(n,x,1.5,5.7,{fontSize:24});
 s.addChart(pres.charts.BAR,[{name:n+" error (cm)",labels:["Baseline","Exposure","Soft weights","Both (ours)"],values:v}],{...ax,x,y:2,w:5.7,h:4.6,barGapWidthPct:55,chartColors:["9A9A9A","9A9A9A","9A9A9A","1B7F8C"],dataLabelFormatCode:"0",catAxisLabelFontSize:16,valAxisMinVal:0,valAxisMaxVal:mx,altText:n+" ablation"})});
foot("Position RMSE in cm, mean of 8 runs.");
(async()=>{await pres.writeFile({fileName:"deck.pptx"});await applyTheme("deck.pptx",THEME)})();
