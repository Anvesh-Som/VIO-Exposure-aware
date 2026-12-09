const pptxgen=require("pptxgenjs"),fs=require("fs"),{applyTheme}=require(process.env.SK+"/scripts/apply_theme.js");
const pres=new pptxgen();pres.layout="LAYOUT_WIDE";pres.title="Training-free exposure-aware VIO";
const THEME={name:"VIO",headFontFace:"Calibri",bodyFontFace:"Calibri",colors:{dk1:"222222",lt1:"FFFFFF",dk2:"5A5A5A",lt2:"F0F0F0",accent1:"1B7F8C",accent2:"F28C28",accent3:"9A9A9A",accent4:"BFE3E7",accent5:"FBD9B5",accent6:"6B5FA8",hlink:"1B7F8C",folHlink:"5A5A5A"}};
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
const vid=(n,x,y,w,h)=>s.addImage({path:__dirname+"/gif/"+n+".gif",x,y,w,h,objectName:"animation "+n,altText:"Animation: "+n});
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
// 5 main figure
slide("Method overview: from exposure time to track weights","Main figure. Grey parts are standard OpenVINS. One: the gyro is integrated over the exposure, every viewing ray is rotated, and this gives the smear length L of each tracked point. Two: L sets the size of the error circle. Three: the filter alternates ten times between track weights and the pose correction, and no track is cut by a hard threshold. All photos are real (mocap-shake, frame 224).");
{const P=(x,y,w,h,c,t=0,ln)=>s.addShape(S.ROUNDED_RECTANGLE,{x,y,w,h,rectRadius:.1,fill:{color:c,transparency:t},line:ln?{color:ln,width:1.5}:undefined});
 const L=(x,y,w,h,o={})=>s.addShape(S.LINE,{x,y,w,h,line:{color:INK,width:1.75,...o}}),A=(x,y,w,h=0,f)=>s.addShape(S.LINE,{x,y,w,h,flipV:!!f,line:{color:INK,width:1.75,endArrowType:"triangle"}});
 const t=(a,x,y,w,o={})=>T(a,x,y,w,{h:.3,fontSize:14,...o}),V=C.accent6;
 // inputs
 [0,1,2].forEach(i=>{s.addShape(S.RECTANGLE,{x:.42+i*.16,y:1.5+i*.14,w:1.31,h:1.31,fill:{color:WH}});s.addImage({path:M+`fig_frame${i}.jpg`,x:.45+i*.16,y:1.53+i*.14,w:1.25,h:1.25,altText:"Input photo"})});t("Photos",.45,3.12,1.6);
 const G=JSON.parse(fs.readFileSync(M+"gyro.json")),gx=.45,gy=3.75,gw=1.7,gh=1.4,X=v=>(v+125)/250*gw,mx=1.08*Math.max(...G.w.flat().map(Math.abs));P(gx,gy,gw,gh,WH,0,GR);
 G.e.forEach(([c,e])=>s.addShape(S.RECTANGLE,{x:gx+Math.max(.02,X(c-e/2)),y:gy+.05,w:e/250*gw,h:gh-.1,fill:{color:OR,transparency:35}}));
 [TEAL,V,GR].forEach((c,j)=>s.addShape(S.CUSTOM_GEOMETRY,{x:gx,y:gy,w:gw,h:gh,line:{color:c,width:1.75},points:G.t.map((v,i)=>({x:X(v),y:gh/2-G.w[i][j]/mx*gh/2,...(i?{}:{moveTo:true})}))}));
 t("Gyro, exposure time",.3,5.2,2);
 // front end
 P(2.75,1.5,3.35,1.5,BOX);pic("fig_tracks.jpg",2.87,1.62,1.26,0,"Tracked points");t("KLT tracking",4.25,2.1,1.75,{fontSize:16});A(2.1,2.25,.6);A(6.1,2.25,3.4);t("Feature tracks",6.6,1.9,2.4);A(4.42,3,0,.37);t("points",4.5,3.04,.8,{align:"left"});
 // 1
 P(2.75,3.4,3.35,2.2,LT,55,TEAL);t("1  Predict smear",2.9,3.47,3,{bold:true,color:TEAL,fontSize:16,align:"left"});P(2.9,4.2,1.35,.95,WH,0,TEAL);t("Rotate rays during exposure",2.95,4.22,1.25,{h:.9});A(4.25,4.67,.3);pic("fig_smear.jpg",4.58,3.95,1.4,0,"Predicted smear");A(2.17,4.45,.55);
 A(6.1,4.67,.42);pic("eq_sL.png",6.23,4.4,.15,.165,"L");
 // 2
 P(6.55,3.4,2.5,2.2,C.accent5,55,OR);t("2  Size error circle",6.65,3.47,2.35,{bold:true,color:INK,fontSize:16,align:"left"});
 P(6.67,4.15,.82,1.0,WH,0,OR);s.addShape(S.CUSTOM_GEOMETRY,{x:6.75,y:4.3,w:.66,h:.7,line:{color:OR,width:2.5},points:[0,1,2,3,4,5,6,7,8].map(i=>({x:i*.0825,y:.7-.28*Math.sqrt(1+(i/8*2.2)**2),...(i?{}:{moveTo:true})}))});
 pic("fig_circles.jpg",7.58,3.95,1.35,0,"Error circles");A(9.05,4.67,.47);pic("eq_ss.png",9.09,4.35,.38,.21,"sigma of L");
 // 3
 P(9.55,1.5,2.0,4.1,V,86,V);t("3  Soft update",9.65,1.57,1.85,{bold:true,color:V,fontSize:16,align:"left"});
 [[9.95,3,4.5],[10.55,3.12,2.5],[11.15,3,1]].forEach(([x,y,w])=>{const px=10.55,py=2.15;s.addShape(S.LINE,{x:Math.min(x,px),y:py,w:Math.abs(x-px),h:y-py,flipH:x<px,line:{color:V,width:w}});s.addShape(S.ISOSCELES_TRIANGLE,{x:x-.14,y:y-.06,w:.28,h:.22,flipV:true,fill:{color:INK}})});dot(10.55,2.15,.1,{fill:{color:OR}});
 P(9.75,3.6,1.6,.5,WH,0,V);t("Weights",9.85,3.7,.95);pic("eq_sw.png",10.88,3.78,.26,.2,"w_j");P(9.75,4.85,1.6,.5,WH,0,V);t("Pose",9.9,4.95,.75);pic("eq_sx.png",10.72,5.0,.27,.2,"delta x");A(10.1,4.1,0,.72);A(11.0,4.13,0,.72,1);t("× 10",10.2,4.32,.7,{bold:true,color:V});
 A(11.55,3.5,.35);P(11.95,2.95,1.0,1.1,BOX);s.addShape(S.CUSTOM_GEOMETRY,{x:12.08,y:3.15,w:.72,h:.7,line:{color:TEAL,width:3},points:[{x:0,y:.65,moveTo:true},{x:.25,y:.1,curve:{type:"cubic",x1:.05,y1:.2,x2:.12,y2:.05}},{x:.7,y:.05,curve:{type:"cubic",x1:.45,y1:.15,x2:.45,y2:.85}}]});dot(12.78,3.2,.07,{fill:{color:OR}});t("Trajectory",11.85,4.1,1.2);
 // imu
 L(1.3,5.55,0,.75);A(1.3,6.3,1.4);P(2.75,6.0,3.35,.6,BOX);t("IMU propagation",2.85,6.15,3.15,{fontSize:16});L(6.1,6.3,4.45,0);A(10.55,5.63,0,.67,1);t("Predicted pose",6.9,5.97,2.4);
 P(11.15,6.1,.22,.18,LT,0,TEAL);t("Ours",11.45,6.04,1.4,{align:"left"});P(11.15,6.45,.22,.18,BOX,0,GR);t("OpenVINS",11.45,6.39,1.4,{align:"left"})}
// 6
slide("Step 1: gyro and exposure time predict every smear","While the shutter is open for tau seconds, the camera rotates. A point therefore slides from p minus to p plus. We integrate the bias-corrected gyro (in the camera frame) over half the exposure in each direction and project the rotated ray with the fisheye model. Right: three lamps in real photos; the orange line never looks at the photo. Predicted lengths 9, 18 and 31 pixels.");
{const ray=(y,h,f)=>s.addShape(S.LINE,{x:2.05,y,w:3,h,flipV:f,line:{color:MUT,width:2}});ray(2.05,.85,true);ray(2.9,.85,false);s.addShape(S.LINE,{x:5.05,y:1.6,w:0,h:2.6,line:{color:INK,width:3}});s.addShape(S.LINE,{x:5.05,y:2.05,w:0,h:1.7,line:{color:OR,width:9}});
 cam(1.55,2.95,.55);s.addShape(S.ARC,{x:1.15,y:1.9,w:2.0,h:2.0,angleRange:[322,38],line:{color:TEAL,width:4,endArrowType:"triangle"}});
 T("Shutter opens",5.2,1.85,1.6,{h:.4,fontSize:16,align:"left"});T("Smear",5.25,2.65,1.4,{fontSize:22,bold:true,align:"left"});T("Shutter closes",5.2,3.55,1.6,{h:.4,fontSize:16,align:"left"});
 pic("eq_proj.png",.7,4.5,5.5,.763,"Projection of the rotated ray");pic("eq_smear.png",.7,5.5,1.96,.389,"Smear length");T("τ exposure,  ω gyro,  b bias,  π camera model",.7,6.15,5.8,{h:.4,fontSize:16,color:MUT,align:"left"});
 [0,1,2].forEach(i=>{const x=7.15+i*1.92;pic(`lamp${i}_photo.jpg`,x,1.5,1.8,0,"Lamp smeared by motion");pic(`lamp${i}_pred.jpg`,x,4.05,1.8,0,"Same lamp with the predicted smear")});T("Real photo",7.15,3.35,5.64,{fontSize:20});T("Our prediction",7.15,5.9,5.64,{fontSize:20,bold:true,color:OR})}
// 7
slide("Step 2: longer smear, larger point error, larger error circle","Left: error circles on the real video at half speed, enlarged for display; orange means a smear above 6 pixels. Right: measured reprojection error (robust standard deviation of the baseline's residuals) against the predicted smear, on three sequences. It includes pose error, so it is an effective noise. sigma0 = 0.6 px and a = 0.065 come from the residual curve of mocap-shake, scaled by 1.4 for short tracks. They were not tuned on trajectory error.");
vid("circles",.7,1.5,4.6,4.6);dot(1.5,6.4,.09,{line:{color:TEAL,width:2}});T("Sharp",1.7,6.15,.9,{fontSize:18,align:"left"});dot(3.4,6.4,.16,{line:{color:OR,width:2}});T("Blurred",3.7,6.15,1.2,{fontSize:18,align:"left"});
T("Measured point error (pixels)",5.8,1.4,6.9,{h:.4,fontSize:18,color:MUT});
{const lab=["0–3","3–6","6–12","> 12"];s.addChart(pres.charts.BAR,[{name:"running-easy",labels:lab,values:[.298,.546,.603,1.11]},{name:"shake",labels:lab,values:[.436,.466,.57,.811]},{name:"shake2",labels:lab,values:[.56,.682,.866,.919]}],{...ax,x:5.8,y:1.8,w:6.9,h:3.5,chartColors:[TEAL,OR,C.accent6],barGapWidthPct:45,dataLabelFormatCode:"0.0",dataLabelFontSize:14,showLegend:true,legendPos:"t",legendFontSize:16,legendFontFace:"+mn-lt",legendColor:"222222",valAxisMinVal:0,valAxisMaxVal:1.25,altText:"Point error by smear length on three sequences"})}
T("Predicted smear (pixels)",5.8,5.3,6.9,{h:.35,fontSize:18,color:MUT});pic("eq_sigma.png",7.0,5.97,3.04,.45,"sigma squared of L");T("σ₀ = 0.6 px,  a = 0.065",10.3,5.95,2.6,{fontSize:18,color:MUT,align:"left"});
// 8
slide("Step 3: tracks are weighted, not rejected","After dividing by the error circle, the track residual r_j has Student-t noise with nu = 4: most tracks are good, a few are far off. EM alternates between the track weights and the pose correction, ten times per update. m_j is the number of rows of the track; P is the predicted covariance. Right: the weight of a three-frame track (m = 3). The standard chi-square check uses the track fully below 7.8 and not at all above. Student-t filtering is a known tool.");
[["Heavy-tailed noise","model",4.2,1.45],["Weight of each track","w",3.3,2.9],["Pose correction","x",5.0,4.75]].forEach(([t,e,w,y])=>{const b=fs.readFileSync(M+`eq_${e}.png`),h=w*b.readUInt32BE(20)/b.readUInt32BE(16);T(t,1.65,y,4.8,{h:.4,fontSize:18,bold:true,color:C.accent6,align:"left"});pic(`eq_${e}.png`,1.65,y+.5,w,h,t)});
s.addShape(S.LEFT_BRACKET,{x:1.38,y:3.0,w:.14,h:2.75,line:{color:C.accent6,width:2.5}});T("× 10",.65,4.15,.65,{fontSize:18,bold:true,color:C.accent6});
{const x0=7.75,y0=5.6,w=4.85,h=3.2,X=v=>v/20*w,Y=v=>h-v/2*h,ln=(x,y,w,h,c,k)=>s.addShape(S.LINE,{x,y,w,h,line:{color:c,width:k}}); // drawn, not a chart: the x axis has no numbers
 T("Weight",7.1,1.4,1.2,{h:.4,fontSize:18,color:MUT,align:"left"});[.5,1,1.5,2].forEach(v=>ln(x0,y0-v/2*h,w,0,C.background2,1.5));[0,.5,1,1.5,2].forEach(v=>T(v.toFixed(1),x0-.65,y0-v/2*h-.15,.5,{h:.3,fontSize:16,align:"right"}));
 ln(x0,y0-h,0,h,INK,1.25);ln(x0,y0,w,0,INK,1.25);
 const curve=(p,c)=>s.addShape(S.CUSTOM_GEOMETRY,{x:x0,y:y0-h,w,h,line:{color:c,width:4.5},points:p.map(([a,b],i)=>({x:X(a),y:Y(b),...(i?{}:{moveTo:true})}))});
 curve([[0,1],[7.81,1],[7.81,0],[20,0]],GR);curve([...Array(81).keys()].map(i=>[i/4,7/(4+i/4)]),TEAL);
 [["Standard filter",GR,9.0],["Ours",TEAL,11.2]].forEach(([t,c,x])=>{ln(x,1.95,.35,0,c,5);T(t,x+.45,1.75,1.7,{h:.4,fontSize:18,align:"left"})});T("Track error  →",x0,5.8,w,{h:.4,fontSize:18,color:MUT})}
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
// analysis 1: when blur hurts
slide("Blur hurts most when long exposure meets fast motion","Same exposure time, five sequences. Real frames re-exposed to 20 ms with the real gyro (synthetic, rotation only). The photos have the median smear of their sequence: 4 pixels on desk, 25 on shake. Median smear at 20 ms: 3d-trans 3, 6dof 5, desk 4, desk2 4, shake 25 pixels. Left chart: mean error of the baseline (8 starts) divided by its error on the original frames. Right chart: tracked points per frame, share left at 20 ms (median of one run per sequence). On shake half of the points are lost. On desk2 almost all points stay but the error still grows by half, so there the points become less accurate. The next slide looks closer at shake.");
pic("ana_slow.jpg",.7,1.5,2.15,0,"Slow motion at 20 ms");T("Slow, 20 ms",.7,3.68,2.15,{h:.35,fontSize:18});pic("ana_fast.jpg",.7,4.15,2.15,0,"Fast motion at 20 ms");T("Fast, 20 ms",.7,6.33,2.15,{h:.35,fontSize:18});
{const lab=["3d-trans","6dof","desk","desk2","shake"],k=["9A9A9A","9A9A9A","9A9A9A","9A9A9A","F28C28"];
[["Error at 20 ms (× original)",[.97,1.12,1.23,1.49,4.33],3.2,"0.0\"×\"",5],["Tracked points left at 20 ms",[129/140,135/156,70/79,122/131,35/70],8.15,"0%",1.1]].forEach(([t,v,x,f,mx])=>{T(t,x,1.4,4.6,{h:.4,fontSize:18,color:MUT});
 s.addChart(pres.charts.BAR,[{name:t,labels:lab,values:v.map(a=>+a.toFixed(3))}],{...ax,x,y:1.85,w:4.6,h:4.65,chartColors:k,barGapWidthPct:50,dataLabelFormatCode:f,catAxisLabelFontSize:16,valAxisMinVal:0,valAxisMaxVal:mx,altText:t})})}
foot("OpenVINS baseline on synthetic blur. Error: mean of 8 runs. Points: median per frame, one run.");
// stress test
slide("Heavy blur: the baseline fails in 7 of 8 runs, ours in none","Controlled test on synthetic blur: real frames of mocap-shake re-exposed to 10, 20 and 30 ms with the real gyro (rotation only, no added noise). Median of 8 starts, cm: baseline 2.7, 6.2, 13.3; ours 2.5, 4.9, 7.9. At 30 ms the baseline exceeds 1 m in 7 of 8 runs, soft weights alone in 1, ours in 0. At 20 ms ours beats soft weights alone in 8 of 8 starts. On all five tested sequences our median error is below the baseline at 10, 20 and 30 ms; on desk and 6dof the blur term itself does not help. At 40 ms some shake runs of the tested methods do not start, so it is not shown.");
pic("ex_native.jpg",.7,1.5,2.15,0,"Original frame");T("Original",.7,3.68,2.15,{h:.35,fontSize:18});pic("ex_b30.jpg",.7,4.15,2.15,0,"Same frame with 30 ms exposure");T("30 ms",.7,6.33,2.15,{h:.35,fontSize:18});
T("Position error (cm)",3.3,1.4,5.2,{h:.4,fontSize:18,color:MUT});
{const lab=["Original","10 ms","20 ms"];s.addChart(pres.charts.BAR,[{name:"Baseline",labels:lab,values:[2.682,6.189,13.281]},{name:"Ours",labels:lab,values:[2.505,4.858,7.936]}],{...ax,x:3.3,y:1.8,w:5.2,h:4.6,chartColors:[GR,TEAL],barGapWidthPct:55,dataLabelFormatCode:"0.0",showLegend:true,legendPos:"t",legendFontSize:16,legendFontFace:"+mn-lt",legendColor:"222222",valAxisMinVal:0,valAxisMaxVal:15,altText:"Position error against exposure time"})}
T("Failed runs at 30 ms (of 8)",8.9,1.4,3.8,{h:.4,fontSize:18,color:MUT});
s.addChart(pres.charts.BAR,[{name:"Runs above 1 m error at 30 ms",labels:["Baseline","Soft weights","Ours"],values:[7,1,0]}],{...ax,x:8.9,y:2.15,w:3.8,h:4.25,chartColors:["9A9A9A","9A9A9A","1B7F8C"],barGapWidthPct:55,dataLabelFormatCode:"0",catAxisLabelFontSize:16,valAxisMinVal:0,valAxisMaxVal:8,altText:"Failed runs at 30 ms"});
foot("Synthetic blur on mocap-shake, median of 8 runs. Failed: error above 1 m.");
// analysis 2: IMU noise
slide("With tuned IMU noise, most of the exposure gain disappears","Where does the gain come from? We swept 12 IMU noise settings (white noise x1, 2, 4, 8; bias random walk x1, 20, 100 of the calibration values), 13 sequences, 4 starts, 5 methods: 3120 runs. The criteria were fixed before running. Left: error against the OpenVINS baseline, geometric mean, each run capped at 10 m. Grey: everyone uses the calibration values. Teal: every method, the baseline included, uses its own best setting, chosen on the other 12 sequences. Exposure noise goes from -27 to +1 percent, exposure noise plus point correction from -26 to -2, soft weights without exposure from -46 to -17. One diverging baseline run on shake2 weighs a lot: without shake2 the tuned numbers are +12, +9 and -7 percent. Right: for each of the 12 settings, on how many of 13 sequences the full exposure pipeline (noise plus point correction) is better in at least 3 of 4 starts: never more than 5. Exposure noise alone is also 2 to 5. The combination called ours was not part of this sweep; the result slides use one fixed larger setting (TUM-VI values) for baseline and ours alike. The best values lie at the edge of the sweep. One estimator, one dataset. Advice: check the IMU noise first, test many sequences and starts, and always include a control without exposure.");
T("Error vs. baseline",.7,1.4,6.4,{h:.4,fontSize:18,color:MUT});
{const lab=["Exposure noise","+ Point correction","Soft weights only"];s.addChart(pres.charts.BAR,[{name:"Original IMU noise",labels:lab,values:[-.266,-0.26478,-.462]},{name:"Tuned IMU noise",labels:lab,values:[.013,-.023,-.169]}],{...ax,x:.7,y:1.8,w:6.4,h:4.75,chartColors:[GR,TEAL],barGapWidthPct:45,dataLabelFormatCode:"+0%;-0%",catAxisLabelPos:"high",catAxisLabelFontSize:16,showLegend:true,legendPos:"b",legendFontSize:16,legendFontFace:"+mn-lt",legendColor:"222222",valAxisMinVal:-.55,valAxisMaxVal:.1,altText:"Error against the baseline with original and tuned IMU noise"})}
T("Sequences improved by exposure (of 13)",7.6,1.4,5.1,{h:.4,fontSize:18,color:MUT});
{const v=[5,4,3,4,5,2,4,4,4,3,3,3],x0=7.8,y0=5.75,h=3.7,w=4.8,u=w/12,H=n=>n/13*h; // drawn: fixed 0-13 scale with a marked half line
 v.forEach((n,i)=>{s.addShape(S.RECTANGLE,{x:x0+i*u+.06,y:y0-H(n),w:u-.12,h:H(n),fill:{color:OR}});T(String(n),x0+i*u,y0-H(n)-.36,u,{h:.32,fontSize:16})});
 s.addShape(S.LINE,{x:x0,y:y0,w,h:0,line:{color:INK,width:1.25}});[[6.5,"Half of the sequences"],[13,"All 13"]].forEach(([n,t])=>{s.addShape(S.LINE,{x:x0,y:y0-H(n),w,h:0,line:{color:MUT,width:1.5,dashType:"dash"}});T(t,x0,y0-H(n)+(n>7?.05:-.38),w,{h:.32,fontSize:16,color:MUT,align:"right"})});
 T("12 IMU noise settings",x0,5.9,w,{h:.4,fontSize:18,color:MUT})}
foot("3120 runs. Tuned: each method's best setting, chosen on the other sequences. Without shake2: +12%, +9%, −7%.");
// limitations
slide("Limitations: what the method does not solve yet","One: only rotation is modelled; close objects also smear when the camera moves sideways. Two: most of the gain comes from soft weighting; the blur term adds a repeatable gain mainly on the running sequences and under heavy synthetic blur on shake. Three: the filter's own uncertainty is too small (measured with earlier IMU settings), so we claim accuracy, not calibrated uncertainty. Four: every method diverges on bike-easy, and on two other datasets soft weighting is better on 3 of 5 sequences.");
[["Rotation blur only","Sideways motion is ignored"],["Blur term helps little","Except running and heavy blur"],["Overconfident filter","Error exceeds its own estimate"],["Not every scene","3 of 5 on other datasets; bike-easy diverges"]].forEach(([a,b],i)=>{const x=.7+i*3.05,c=x+1.4;box(x,1.8,2.8,2.6);T(a,x-.1,4.6,3,{fontSize:22,bold:true});T(b,x+.1,5.15,2.6,{h:.8,fontSize:18,color:MUT,valign:"top"});
 if(i==0){cam(c,2.95,.65);s.addShape(S.LINE,{x:c-.7,y:3.85,w:1.4,h:0,line:{color:TEAL,width:4,endArrowType:"triangle",dashType:"dash"}})}
 if(i==1){[[GR,1.75],[TEAL,.62],[TEAL,.56]].forEach(([k,h],j)=>s.addShape(S.RECTANGLE,{x:c-.85+j*.62,y:4.1-h,w:.46,h,fill:{color:k}}))}
 if(i==2){dot(c-.3,3.3,.5,{fill:{color:LT},line:{color:TEAL,width:3}});dot(c-.3,3.3,.07,{fill:{color:TEAL}});dot(c+.75,2.4,.13,{fill:{color:OR}});s.addShape(S.LINE,{x:c-.3,y:2.4,w:1.05,h:.9,flipV:true,line:{color:MUT,width:2,dashType:"dash"}})}
 if(i==3)[0,1,2,3,4].forEach(j=>dot(c-.92+j*.46,3.1,.18,{fill:{color:j<3?TEAL:C.accent3}}))});
(async()=>{await pres.writeFile({fileName:"VIO_exposure_slides_gif.pptx"});await applyTheme("VIO_exposure_slides_gif.pptx",THEME)})();
