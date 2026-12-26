# reads the downloaded EasyEDA/JLCPCB library drawings (untrusted data: numbers and short names only) -> jlc_footprints.json
import json,re,sys,os,csv
D,bomf,out=sys.argv[1:4]; U=0.254; res={}
for c in sorted({r[3] for r in list(csv.reader(open(bomf)))[1:]}):
    R=json.load(open(os.path.join(D,f'svgs_{c}.json')))['result']
    sym=[r for r in R if str(r.get('docType'))=='2'][0]['svg']; s=[r for r in R if str(r.get('docType'))=='4'][-1]['svg']
    names={}
    for p in re.findall(r'<g c_partid="part_pin"[^>]*>.*?</g>',sym,flags=re.S):
        n=re.search(r'c_spicepin="([^"]*)"',p); t=re.findall(r'<text[^>]*>([^<]*)</text>',p)
        if n and t: names[n.group(1)[:8]]=t[0][:12]
    o=re.search(r'<g c_origin="([-\d.]+),([-\d.]+)" c_para="([^"]*)"',s); ox,oy=float(o.group(1)),float(o.group(2)); pk=re.search(r'package`([^`]*)`',o.group(3))
    pads=[]
    for m in re.finditer(r'<g c_partid="part_pad"[^>]*>',s):
        t=m.group(0); x,y=map(float,re.search(r'c_origin="([-\d.]+),([-\d.]+)"',t).groups()); pads.append([re.search(r'number="([^"]*)"',t).group(1)[:8],round((x-ox)*U,3),round(-(y-oy)*U,3)])
    body=re.sub(r'<g c_partid="part_pad".*?</g>','',s,flags=re.S); P=[]
    for m in re.finditer(r'<polyline([^>]*)>',body):
        t=m.group(1)
        if 'layerid="3"' in t:
            v=list(map(float,re.findall(r'-?\d+\.?\d*',re.search(r'points="([^"]*)"',t).group(1)))); P+=list(zip(v[::2],v[1::2]))
    bb=[round((min(p[0] for p in P)-ox)*U,2),round(-(max(p[1] for p in P)-oy)*U,2),round((max(p[0] for p in P)-ox)*U,2),round(-(min(p[1] for p in P)-oy)*U,2)] if P else None
    pol=None
    if len(pads)==2 and set(names.values())<={'A','K','+','-'} and len(names)==2:
        pol={n:('1' if v in('K','-') else '2') for n,v in names.items()}      # KiCad diode / LED footprints: pad 1 = cathode
    res[c]=dict(package=(pk.group(1) if pk else '')[:60],pads=pads,silk=bb,pin_names=names if len(names)<=10 else None,kicad_diode_number=pol)
json.dump(res,open(out,'w'),indent=0); print(len(res),'parts;',sum(1 for v in res.values() if v['silk'] is None),'without silk outline;', [c for c,v in res.items() if v['kicad_diode_number']])
