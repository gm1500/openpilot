using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct CustomReserved0 @0x81c2f05a394cf4af {
}

struct CustomReserved1 @0xaedffd8f31e7b55d {
}

struct CustomReserved2 @0xf35cc4560bbf6ec2 {
}

struct StopTargetState {
  active @0 :Bool;
  distance @1 :Float32; # remaining ego travel to the tracked target, -1 when inactive
  holding @2 :Bool;
  horizonCandidate @3 :Bool;
  horizonStable @4 :Bool; # strict stop or temporally qualified converging endpoint
  horizonDistance @5 :Float32; # unshifted candidate stop travel, -1 when absent
  horizonRemaining @6 :Float32; # seconds of compact trajectory after endpoint onset
  horizonStableTime @7 :Float32; # fresh candidate duration, seconds
  horizonSpread @8 :Float32; # travel-compensated endpoint spread, metres
  approaching @9 :Bool; # E2E approach enabled; no stationary virtual obstacle
  approachDistance @10 :Float32; # age-compensated endpoint preview, not a committed stop
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}

struct LanePolicyState {
  valid @0 :Bool;
  enabled @1 :Bool;
  active @2 :Bool;
  leftSource @3 :BoundarySource;
  rightSource @4 :BoundarySource;
  enum BoundarySource {
    none @0;
    painted @1;
    learnedWidth @2; # opposite current painted line plus a qualified remembered width
  }
}
