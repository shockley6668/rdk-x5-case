# 坐标：RDK X5 板顶面 z=0，板左下角为原点；屏幕朝 -Z，IMU 朝 +Z；y=0 是 Type-C 那一边（用的时候朝上）
import cadquery as cq
P=dict(
 gx0=-0.99,gx1=91.45,gy0=-2.51,gy1=58.49,gr=4.0,zg=-16.1,   # 玻璃
 rim=3.5,gap=0.4,lip=1.6,lip_t=1.6,lip_gap=0.2,
 z_split=-7.6,flange=3.0,z_in=28.0,back=2.2,
 bx0=-2.6,bx1=88.6,by0=-3.6,by1=58.8,wall=2.0,
 scr_in=2.8,pilot=2.1,clear=2.9,head=5.6)
globals().update(P)
fx0,fx1,fy0,fy1=gx0-rim,gx1+rim,gy0-rim,gy1+rim
z_front=zg-lip_gap-lip_t; z_fl=z_split+flange; z_out=z_in+back
SCR=[(fx0+scr_in,fy0+scr_in),(fx1-scr_in,fy0+scr_in),(fx0+scr_in,fy1-scr_in),(fx1-scr_in,fy1-scr_in)]
def box(x0,x1,y0,y1,z0,z1): return cq.Workplane().box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def rr(x0,x1,y0,y1,r,z0,z1,taper=0):
    if not isinstance(r,(tuple,list)): r=(r,)*4       # 顺序 左上(x0,y0) 右上(x1,y0) 右下(x1,y1) 左下(x0,y1)
    a,b,c,d=r; k=0.29289322
    w=(cq.Workplane("XY",origin=(0,0,z0)).moveTo(x0+a,y0).lineTo(x1-b,y0).threePointArc((x1-b*k,y0+b*k),(x1,y0+b))
       .lineTo(x1,y1-c).threePointArc((x1-c*k,y1-c*k),(x1-c,y1)).lineTo(x0+d,y1).threePointArc((x0+d*k,y1-d*k),(x0,y1-d))
       .lineTo(x0,y0+a).threePointArc((x0+a*k,y0+a*k),(x0+a,y0)).close())
    return w.extrude(z1-z0,taper=taper)
def cyl(x,y,d,z0,z1): return cq.Workplane("XY",origin=(x,y,z0)).circle(d/2).extrude(z1-z0)
def slotY(x,y0,y1,w,z0,z1): return cq.Workplane("XY",origin=(x,(y0+y1)/2,z0)).slot2D(y1-y0,w,90).extrude(z1-z0)
def winY(x0,x1,z0,z1,r,y0,y1): return box(x0,x1,y0,y1,z0,z1).edges("|Y").fillet(r)
def slotZ(x,z0,z1,w,y0,y1): return winY(x-w/2,x+w/2,z0,z1,w/2-.01,y0,y1)

def frame():
    f=rr(fx0,fx1,fy0,fy1,4,z_front,z_split).faces("<Z").edges().chamfer(1.0)
    f=f.cut(rr(gx0-gap,gx1+gap,gy0-gap,gy1+gap,gr+gap,zg-lip_gap,z_split+1))
    i=lip; o=rr(gx0+i,gx1-i,gy0+i,gy1-i,gr-i,z_front-1,z_split); f=f.cut(o)
    c=1.1; f=f.cut(rr(gx0+i-c,gx1-i+c,gy0+i-c,gy1-i+c,gr-i+c,z_front,z_front+c,taper=45))
    f=f.cut(box(gx0-gap-1.2,0,4,20,zg+.8,z_split+1))          # 屏幕软排线让位
    for x,y in SCR: f=f.cut(cyl(x,y,pilot,z_split-7,z_split+1))
    return f

def shell():
    h=fx1-bx1
    s=rr(fx0,fx1,fy0,fy1,4,z_split,z_fl)
    s=s.union(rr(fx0,fx1,fy0,fy1,4,z_fl,z_fl+3.9,taper=45).union(rr(fx0+3.9,fx1-3.9,fy0+3.9,fy1-3.9,.1,z_fl+3.9,z_fl+h,taper=45)))
    s=s.union(rr(bx0,bx1,by0,by1,(7,4.5,4.5,6),z_split,z_out).faces(">Z").edges().chamfer(1.5))
    w=wall; s=s.cut(rr(bx0+w,bx1-w,by0+w,by1-w,(5,2.5,2.5,4),z_split-1,z_in))
    # 接口：先让出装入通道，再开窗
    for y0,y1,zt in ((1.7,18.7,13.9),(21.55,36.85,16.6),(39.5,54.85,16.6)):
        s=s.cut(box(84,bx1,y0,y1,z_split-1,zt)).cut(box(84,fx1+1,y0,y1,z_fl,zt))
    for y0,y1 in ((1.5,19.2),(21.0,37.3),(39.1,55.1)): s=s.cut(box(bx1,fx1+1,y0,y1,z_fl,10))
    for y0,y1,zt in ((33.6,49.4,6.5),(24.15,31.25,5.15),(19.9,32.0,-0.9)):
        s=s.cut(box(bx0,2,y0,y1,z_split-1,zt)).cut(box(fx0-1,2,y0,y1,z_fl,zt))
    s=s.cut(box(fx0-1,bx0,18.5,52.5,z_fl,10))
    for x0,x1,zc,hh in ((4.98,17.38,1.58,3.6),(19.68,31.88,1.58,3.6),(33.0,43.9,1.3,4.0)):
        s=s.cut(winY(x0,x1,zc-hh,zc+hh,1.5,fy0-1,by0+w+.5))
    s=s.cut(winY(64.0,70.7,-0.6,5.0,1.0,by1-w-.5,fy1+1))          # CAN
    # 定位止口
    g=.15; t=1.1
    s=s.union(box(8,80,gy0-gap+g,gy0-gap+g+t,z_split-1.5,z_split+.5)).union(box(8,80,gy1+gap-g-t,gy1+gap-g,z_split-1.5,z_split+.5))
    s=s.union(box(gx1+gap-g-t,gx1+gap-g,6,50,z_split-1.5,z_split+.5))
    # IMU 转接板压柱
    for x,y in ((3.51,3.5),(3.51,52.49),(61.51,52.49)): s=s.union(cyl(x,y,5.6,13.2,z_in+.5))
    # 锁板螺丝柱
    X,Y=61.51,3.5
    p=cyl(X,Y,8.6,0,z_in+.5).union(box(X-.9,X+.9,by0+w-.3,Y,5,z_in+.5))
    p=p.cut(box(X-6,X+6,6.5,9,-1,9.5)); s=s.union(p)
    s=s.cut(cyl(X,Y,2.9,-1,5)).cut(cyl(X,Y,5.4,2.0,z_out+1)).cut(box(X-2.2,X+2.2,Y,7,2.0,9.5))
    # 前后壳螺丝
    for x,y in SCR: s=s.cut(cyl(x,y,clear,z_split-1,z_fl+1)).cut(cyl(x,y,head,z_fl,z_out+1))
    # 散热与摄像头排线槽
    xs=[36.07+6.35*i for i in range(6)]
    for x in xs:
        a=10.5 if abs(x-61.5)<1 else 1.0
        s=s.cut(slotY(x,a,21.5,3,z_in-1,z_out+1)).cut(slotY(x,26,48,3,z_in-1,z_out+1))
    for x in xs[:4]+[67.82,74.17,80.52]: s=s.cut(slotZ(x,10,24,2.5,by0-1,by0+w+.3))
    for i in range(11): s=s.cut(slotZ(11.5+6.35*i,16,25,2.5,by1-w-.3,by1+1))
    return s
if __name__=="__main__":
    f,s=frame(),shell()
    a=cq.Assembly(); a.add(f,name='front',color=cq.Color(.23,.25,.29)); a.add(s,name='back',color=cq.Color(.94,.47,.2)); a.save('case.step')
    # 打印方向：前框正面朝下，后壳背面朝下
    for n,o in (("front_print",f.translate((-45.2,-28,-z_front))),("back_print",s.rotate((0,0,0),(1,0,0),180).translate((-45.2,28,z_out)))):
        cq.exporters.export(o,n+'.stl',tolerance=.03,angularTolerance=.15)
        b=o.val().BoundingBox(); print(n,round(o.val().Volume()/1000,1),'cm3',[round(q,1) for q in (b.xlen,b.ylen,b.zlen)])
