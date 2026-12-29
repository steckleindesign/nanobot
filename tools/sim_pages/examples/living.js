(()=>{const S=P3.scene,Q=DECOR;S.objects.length=0;P3.app.frame=P3.app.tick=P3.app.job=P3.app.overlay=null;P3.app.paused=true;S.labels=[];
S.centre=[0,-300,400];S.radius=2900;S.sun=P3.norm([-.45,-.62,.95]);S.sky='#e9e4da';
Q.planks({x0:-2300,y0:-2300,x1:2300,y1:900,color:'#b88c5f'});
Q.wall({from:[2300,900],to:[-2300,900],color:'#c9d2c8',openings:[]});Q.wall({from:[-2300,900],to:[-2300,-2300],color:'#c9d2c8'});
Q.window({at:[200,900,1080],w:1300,h:1100,curtains:'#e8dcc4',rod:'#c9a259'});
Q.sofa({at:[-100,420,0],w:1950,fabric:'#7f9488',pillows:['#c9785a','#e6d9bf','#d9b65a']});
Q.throwOver({at:[-1000,420,0],x0:-60,x1:0,path:[[0,0],[1,1]],visible:false});
Q.armchair({at:[1650,-250,0],turn:-62,fabric:'#b86f4e',pillows:['#efe3c8']});
Q.rug({x0:-1150,y0:-1500,x1:1150,y1:0,style:'persian',c:['#c9b796','#8f3d33','#2f4658','#e3c98f']});
Q.table({at:[-50,-700,0],w:1050,d:560,h:420,shelf:true,color:'#8f6440'});Q.mug({at:[-300,-620,420],color:'#e9e2d2',drink:'#4a2f1f'});Q.bookStack({at:[180,-760,420],turn:15});Q.flowers({at:[0,-600,420],h:330});Q.magazines({at:[-250,-820,420],turn:12});
Q.bookshelf({at:[-1750,740,0],w:760,h:1900});Q.plant({at:[1350,600,0],h:1500,kind:'monstera',r:170});Q.plant({at:[-2050,-300,0],h:900,kind:'snake',r:130,color:'#e8e2d5',potMat:'ceramic'});
Q.floorLamp({at:[1080,640,0],on:true});S.lamps.push({p:[1080,560,1380],color:'#ffd9a0',power:.9,reach:1500});
Q.picture({at:[-950,900,1650],art:'hills',w:460,h:580});Q.picture({at:[1500,900,1700],art:'leaf',w:360,h:480,frame:'brass'});Q.socket({at:[1300,900,300]});
Q.cabinet({at:[-2080,-1300,0],turn:-90,w:1200,h:640,rows:[['d','c'],],color:'#a8774a'});
Q.basket({at:[900,-1250,0],fill:'#d9785f'});Q.sunbeam({});
P3.view.at.splice(0,3,0,-200,560);Object.assign(P3.view,{az:-76,el:14,dist:6300,fov:30});P3.teleport(500,-1700,-60)})()
