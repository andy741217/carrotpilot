# Reader schema of the tiles mapd downloads to <mapd_root>/offline (pfeiferj/mapd offline.capnp).
# Only the root is needed: map_tiles.py reads the way records in bulk.
@0xb3f0a5a7c5d1e2f4;

struct Offline {
  minLat @0 :Float64;
  minLon @1 :Float64;
  maxLat @2 :Float64;
  maxLon @3 :Float64;
  ways @4 :AnyPointer;
  overlap @5 :Float64;
}
