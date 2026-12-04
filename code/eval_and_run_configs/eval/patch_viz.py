import sys
p = sys.argv[1]
s = open(p).read()
def rep(old, new):
    global s
    assert s.count(old) == 1, 'not found exactly once: ' + old[:50]
    s = s.replace(old, new)

rep("TOL_NS = 60_000_000", "TOL_NS = 60_000_000\nLIFT = 80.0  # draw paths/markers this far above the clouds so the clouds can never hide them")
rep("        col = '; '.join(str(c) for c in COLORS[r])\n",
    "        col = '; '.join(str(c) for c in COLORS[r])\n"
    "        dim = '; '.join(str(int(c * 0.5)) for c in COLORS[r])\n")
rep("'Line Style': 'Billboards', 'Line Width': 1.2,", "'Line Style': 'Billboards', 'Line Width': 3.0,")
rep("'Value': True, 'Alpha': 1, 'Color': col, 'Color Transformer': 'FlatColor',",
    "'Value': True, 'Alpha': 1, 'Color': dim, 'Color Transformer': 'FlatColor',")
rep("                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z\n",
    "                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, LIFT\n")
rep("            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z\n",
    "            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, LIFT + 1\n")
rep("m.scale.x = m.scale.y = m.scale.z = 5.0", "m.scale.x = m.scale.y = m.scale.z = 12.0")
rep("            s['pub_pos'].publish(m)\n",
    "            s['pub_pos'].publish(m)\n"
    "            t = Marker()\n"
    "            t.header.frame_id = 'viz_' + r\n"
    "            t.header.stamp = now\n"
    "            t.ns = r + '_label'\n"
    "            t.id = 1\n"
    "            t.type = Marker.TEXT_VIEW_FACING\n"
    "            t.action = Marker.ADD\n"
    "            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y + 14.0, LIFT + 2\n"
    "            t.pose.orientation.w = 1.0\n"
    "            t.scale.z = 16.0\n"
    "            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0\n"
    "            t.text = r\n"
    "            s['pub_pos'].publish(t)\n"
    "            s['xy'] = (x, y)\n")
rep("'%s: odom %d, scans %d%s' % (r, s['n_odom'], s['n_cloud'],",
    "'%s: odom %d, scans %d, pos %s, path pts %d%s' % (r, s['n_odom'], s['n_cloud'],\n"
    "                                             ('(%.0f,%.0f)' % s['xy']) if s.get('xy') else '-',\n"
    "                                             len(s['path'].poses),")
open(p, 'w').write(s)
print('patched', p)
