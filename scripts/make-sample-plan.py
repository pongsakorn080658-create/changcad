# Writes resources/sample-plan.dxf: a small floor plan like an architect's DXF
# (grid lines, columns, slab edge, glass line, walls, Thai text, grid bubbles as blocks, a dimension).
import math, os

out = []
def g(code, val): out.append(f"{code}\n{val}")

layers = [("A-GRID", 1, "CENTER"), ("S-COLUMN", 2, "CONTINUOUS"), ("A-SLAB", 6, "DASHED"),
          ("A-GLASS", 1, "DASHED"), ("A-WALL", 4, "CONTINUOUS"), ("A-TEXT", 3, "CONTINUOUS"),
          ("A-DIM", 3, "CONTINUOUS"), ("A-ANNO", 7, "CONTINUOUS")]

g(0, "SECTION"); g(2, "HEADER"); g(9, "$ACADVER"); g(1, "AC1027"); g(9, "$INSUNITS"); g(70, 4); g(0, "ENDSEC")
g(0, "SECTION"); g(2, "TABLES"); g(0, "TABLE"); g(2, "LAYER"); g(70, len(layers))
for n, c, lt in layers:
    g(0, "LAYER"); g(2, n); g(70, 0); g(62, c); g(6, lt)
g(0, "ENDTAB"); g(0, "ENDSEC")

# blocks: grid bubble with an attribute, and a dimension block
g(0, "SECTION"); g(2, "BLOCKS")
g(0, "BLOCK"); g(8, "0"); g(2, "BUBBLE"); g(70, 2); g(10, 0); g(20, 0)
g(0, "CIRCLE"); g(8, "0"); g(10, 0); g(20, 0); g(40, 400)
g(0, "ATTDEF"); g(8, "0"); g(10, 0); g(20, 0); g(40, 300); g(1, "A"); g(3, "GRID"); g(2, "GRID"); g(70, 0)
g(0, "ENDBLK")
g(0, "BLOCK"); g(8, "0"); g(2, "*D1"); g(70, 1); g(10, 0); g(20, 0)
for (x0, y0, x1, y1) in [(0, -1600, 5000, -1600), (0, -1800, 0, -1400), (5000, -1800, 5000, -1400)]:
    g(0, "LINE"); g(8, "A-DIM"); g(10, x0); g(20, y0); g(11, x1); g(21, y1)
g(0, "TEXT"); g(8, "A-DIM"); g(10, 2300); g(20, -1500); g(40, 250); g(1, "5000")
g(0, "ENDBLK")
g(0, "ENDSEC")

g(0, "SECTION"); g(2, "ENTITIES")
def line(layer, a, b):
    g(0, "LINE"); g(8, layer); g(10, a[0]); g(20, a[1]); g(11, b[0]); g(21, b[1])
def pline(layer, pts, closed):
    g(0, "LWPOLYLINE"); g(8, layer); g(90, len(pts)); g(70, 1 if closed else 0)
    for x, y in pts:
        g(10, x); g(20, y)

xs = [0, 5000, 10000, 12800]
ys = [0, 6000]
for i, x in enumerate(xs):
    line("A-GRID", (x, -2600), (x, 8000))
    g(0, "INSERT"); g(8, "A-GRID"); g(66, 1); g(2, "BUBBLE"); g(10, x); g(20, -3000)
    g(0, "ATTRIB"); g(8, "A-GRID"); g(10, x - 100); g(20, -3150); g(40, 300); g(1, "DEFG"[i]); g(2, "GRID"); g(70, 0)
    g(0, "SEQEND")
for y in ys:
    line("A-GRID", (-1500, y), (14500, y))
# columns 300x300 at every grid crossing; one of them drawn with four lines
for x in xs:
    for y in ys:
        p = [(x - 150, y - 150), (x + 150, y - 150), (x + 150, y + 150), (x - 150, y + 150)]
        if x == 10000 and y == 0:
            for k in range(4):
                line("S-COLUMN", p[k], p[(k + 1) % 4])
        else:
            pline("S-COLUMN", p, True)
# slab edge and glass line along the front (like "หน้า SLAB" / "หน้ากระจก")
pline("A-SLAB", [(-600, -600), (13400, -600), (13400, 6600), (-600, 6600)], True)
pline("A-GLASS", [(-600, -781), (13400, -781)], False)
# a few walls at the back
pline("A-WALL", [(0, 6000), (0, 3000), (5000, 3000)], False)
line("A-WALL", (10000, 6000), (10000, 4000))
# texts
g(0, "MTEXT"); g(8, "A-TEXT"); g(10, -600); g(20, -4200); g(40, 350); g(1, "{\\fTahoma|b0;แปลนพื้นชั้น 2 (488-2)}")
g(0, "TEXT"); g(8, "A-ANNO"); g(10, 600); g(20, -1000); g(40, 200); g(1, "หน้ากระจก")
g(0, "TEXT"); g(8, "A-ANNO"); g(10, 600); g(20, -450); g(40, 200); g(1, "หน้า SLAB")
g(0, "DIMENSION"); g(8, "A-DIM"); g(2, "*D1"); g(10, 0); g(20, -1600); g(70, 32)
# something in paper space that must be ignored
g(0, "LINE"); g(8, "A-ANNO"); g(67, 1); g(10, 0); g(20, 0); g(11, 99999); g(21, 99999)
g(0, "ENDSEC"); g(0, "EOF")

path = os.path.join(os.path.dirname(__file__), "..", "resources", "sample-plan.dxf")
with open(path, "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(out) + "\n")
print("wrote", os.path.normpath(path))
