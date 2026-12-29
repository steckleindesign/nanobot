(()=>{const S=P3.scene,Q=DECOR;S.objects.length=0;P3.app.frame=P3.app.tick=P3.app.job=P3.app.overlay=null;P3.app.paused=true;S.labels=[];
S.centre=[0,-300,400];S.radius=2900;S.sun=P3.norm([-.45,-.62,.95]);S.sky='#e9e4da';
Q.tiles({x0:-2300,y0:-2300,x1:2300,y1:900,w:220,pattern:'checker',color:'#ece6d9',b:'#7f938c'});
Q.wall({from:[2300,900],to:[-2300,900],color:'#e4d8c4',panel:950});
Q.door({at:[-1500,900,0],color:'#5d7a70'});Q.door({at:[1700,900,0],glazed:true,color:'#f1ede3',open:0});Q.window({at:[100,900,1080],w:1000,h:1000,blind:'#efe7d6',view:'street'});Q.radiator({at:[100,900,0],w:900});
Q.table({at:[0,-500,0],w:1300,d:800,h:740,legs:'square'});Q.chair({at:[-300,150,0],turn:0,pad:'#c9785a'});Q.chair({at:[320,130,0],turn:8});Q.chair({at:[-900,-500,0],turn:90});Q.bowl({at:[0,-500,740]});Q.laptop({at:[400,-500,740],turn:-20});
Q.cabinet({at:[-700,680,0],w:760,h:850,rows:[['d','d'],['c','c']]});Q.tableLamp({at:[-850,660,850],on:true});Q.plant({at:[-560,660,850],h:330,r:70,kind:'trailing'});
Q.plant({at:[950,600,0],h:1700,kind:'fig',r:160,color:'#e8e2d5',potMat:'ceramic'});Q.plant({at:[1200,-900,0],h:1500,kind:'olive',r:170});Q.plant({at:[1700,-700,0],h:700,kind:'fern',r:130});Q.plant({at:[1500,-1300,0],h:220,kind:'succulent',r:90});Q.plant({at:[1150,-1400,0],h:300,kind:'herb',r:70});
Q.stool({at:[-1500,-900,0]});Q.clock({at:[-700,900,1750]});Q.mirror({at:[900,900,1500],w:480,round:true});Q.rug({x0:-1900,y0:-2100,x1:-300,y1:-1100,style:'diamonds',c:['#e6dcc6','#33475c','#b0563c','#d9b65a']});Q.rug({x0:0,y0:-2200,x1:1000,y1:-1500,style:'stripes'});
Q.candle({at:[-1500,-900,450],on:true});Q.tray({at:[-300,-560,740]});
P3.view.at.splice(0,3,0,-300,650);Object.assign(P3.view,{az:-82,el:17,dist:6000,fov:32});P3.teleport(-700,-1700,-60)})()
