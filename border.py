"""border.osm.pbf: one box around everything in the extract, as the country Taiwan. The extract cuts the real border, and without a country Valhalla
drives on the left"""
import osmium
M = osmium.osm.mutable
WEST, SOUTH, EAST, NORTH = 117.5, 20.0, 123.5, 27.0
w = osmium.SimpleWriter("border.osm.pbf", overwrite=True)
for i, (lon, lat) in enumerate(((WEST, SOUTH), (EAST, SOUTH), (EAST, NORTH), (WEST, NORTH)), 1):
  w.add_node(M.Node(id=i, location=(lon, lat), version=1))
w.add_way(M.Way(id=1, nodes=[1, 2, 3, 4, 1], version=1))
w.add_relation(M.Relation(id=1, version=1, members=[("w", 1, "outer")], tags={
  "type": "boundary", "boundary": "administrative", "admin_level": "2", "name": "臺灣", "name:en": "Taiwan", "ISO3166-1:alpha2": "TW", "ISO3166-1": "TW"}))
w.close()
