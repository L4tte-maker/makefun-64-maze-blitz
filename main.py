import os,sys
# '#' -> '0', every other byte -> '1' (open), for building a bitmask of open cells.
_TRANS=bytes(48 if i==35 else 49 for i in range(256))
def _node(grid,W,s,e):
    # Bidirectional BFS on a wall-padded flat grid, smaller frontier first.
    da=[-1]*len(grid);db=[-1]*len(grid);da[s]=0;db[e]=0
    fa=[s];fb=[e];la=lb=0
    while fa and fb:
        if len(fa)<=len(fb):
            la+=1;nf=[];ap=nf.append
            for x in fa:
                y=x-1
                if grid[y]!=35 and da[y]<0:
                    if db[y]>=0:return la+db[y]
                    da[y]=la;ap(y)
                y=x+1
                if grid[y]!=35 and da[y]<0:
                    if db[y]>=0:return la+db[y]
                    da[y]=la;ap(y)
                y=x-W
                if grid[y]!=35 and da[y]<0:
                    if db[y]>=0:return la+db[y]
                    da[y]=la;ap(y)
                y=x+W
                if grid[y]!=35 and da[y]<0:
                    if db[y]>=0:return la+db[y]
                    da[y]=la;ap(y)
            fa=nf
        else:
            lb+=1;nf=[];ap=nf.append
            for x in fb:
                y=x-1
                if grid[y]!=35 and db[y]<0:
                    if da[y]>=0:return lb+da[y]
                    db[y]=lb;ap(y)
                y=x+1
                if grid[y]!=35 and db[y]<0:
                    if da[y]>=0:return lb+da[y]
                    db[y]=lb;ap(y)
                y=x-W
                if grid[y]!=35 and db[y]<0:
                    if da[y]>=0:return lb+da[y]
                    db[y]=lb;ap(y)
                y=x+W
                if grid[y]!=35 and db[y]<0:
                    if da[y]>=0:return lb+da[y]
                    db[y]=lb;ap(y)
            fb=nf
    return -1
def _node_rows(rows,C):
    W=C+2
    grid=b"#"*W+b"".join(b"#"+r+b"#" for r in rows)+b"#"*W
    return _node(grid,W,grid.find(b"S"),grid.find(b"E"))
def solve(data):
    t=data.split()
    if not t:return ""
    T=int(t[0]);i=1;out=[]
    for _ in range(T):
        R=int(t[i]);C=int(t[i+1]);i+=2
        rows=t[i:i+R];i+=R
        raw=b"".join(rows)
        s=raw.find(b"S");e=raw.find(b"E")
        if s<0 or e<0:
            out.append("-1");continue
        n=R*C;walls=raw.count(35)
        # Dense mazes: node BFS wins (frontiers stay small / die fast).
        if walls*5>=n*2:
            out.append(str(_node_rows(rows,C)));continue
        # Bit-parallel bidirectional BFS: one big-int shift expands a whole
        # frontier level in C. Bit i is cell i (row-major).
        open_mask=int(raw.translate(_TRANS)[::-1],2)
        # Structured walls (long straight runs, e.g. comb corridors) make the
        # path long and frontiers thin: node BFS wins there too.
        if walls>n//12:
            wall_mask=((1<<n)-1)^open_mask
            if (wall_mask&(wall_mask>>C)).bit_count()>walls*0.6:
                out.append(str(_node_rows(rows,C)));continue
        left=((1<<n)-1)//((1<<C)-1) if C>1 else (1<<n)-1
        nright=~(left<<(C-1));nleft=~left
        va=1<<s;vb=1<<e;fa=va;fb=vb;la=lb=0;ans=-1
        while fa and fb:
            fa=((((fa&nright)<<1)|((fa&nleft)>>1)|(fa<<C)|(fa>>C))&open_mask&~va);la+=1
            if fa&vb:ans=la+lb;break
            va|=fa
            if not fa:break
            fb=((((fb&nright)<<1)|((fb&nleft)>>1)|(fb<<C)|(fb>>C))&open_mask&~vb);lb+=1
            if fb&va:ans=la+lb;break
            vb|=fb
            if la+lb>600:
                # Unexpectedly long winding path: finish with node BFS.
                ans=_node_rows(rows,C);break
        out.append(str(ans))
    return "\n".join(out)+"\n"
def main():
    inp=os.environ.get("MAKEFUN_INPUT_DIR","/input")
    outd=os.environ.get("MAKEFUN_OUTPUT_DIR","/output")
    try:files=[f for f in os.listdir(inp) if f.endswith(".in")]
    except OSError:files=[]
    if files:
        os.makedirs(outd,exist_ok=True)
        for f in files:
            with open(os.path.join(inp,f),"rb") as fh:data=fh.read()
            with open(os.path.join(outd,f[:-3]+".out"),"w") as fh:fh.write(solve(data))
    else:
        sys.stdout.write(solve(sys.stdin.buffer.read()))
if __name__=="__main__":main()
