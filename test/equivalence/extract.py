"""Pull the tile-map classes out of segmentation_buffer.hpp into a namespace, so
the old (upstream cf85d3e) and new versions can be compiled side by side.

    python3 extract.py <segmentation_buffer.hpp> <namespace> <out.hpp>
"""
import re
import sys


def extract(src, ns, out):
    s = open(src).read()
    a = s.index('struct CostHeuristicParams')
    stdb = s.index('namespace std {')
    stde = s.index('\n}\n', stdb) + 3
    m = re.search(r'size_t operator\(\)\(const TileIndex& coord\) const \{(.*?)\n        \}',
                  s[stdb:stde], re.S)
    end = s.rfind('/**', 0, s.index('struct PointData'))
    txt = f'namespace {ns} {{\n' + s[a:stdb] + '}\n'
    txt += (f'template<> struct std::hash<{ns}::TileIndex> {{ size_t operator()'
            f'(const {ns}::TileIndex& coord) const {{{m.group(1)}\n}} }};\n')
    txt += f'namespace {ns} {{\n' + s[stde:end] + '}\n'
    open(out, 'w').write(txt)


if __name__ == '__main__':
    extract(*sys.argv[1:4])
