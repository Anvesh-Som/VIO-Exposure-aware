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
