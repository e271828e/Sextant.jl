"""
Sketch: three-slot typed frames for GNC quantities.

Notation (Groves-style):  x^C_{A/B}
  A = subject        (whose position/velocity this is)
  B = reference frame (what it is relative to / differentiated in)
  C = resolving basis (which axes the components are expressed in)

Run with:  julia frames_sketch.jl
"""
module FrameSketch

using StaticArrays
using LinearAlgebra: cross, I

# ---------------------------------------------------------------- frames --
# Frames are singleton types. They are also legal *subjects*: the velocity of
# frame B's origin relative to frame D is just Velocity{B,D,C}.

abstract type Frame end

struct ECI      <: Frame end
struct ECEF     <: Frame end
struct NED{P}   <: Frame end   # NED is position-dependent: P tags the point
struct Body{ID} <: Frame end

# ------------------------------------------------------------ quantities --
# Each quantity type carries exactly the slots it needs -- no more.

"Position of A relative to the origin of frame B, resolved in basis C."
struct Position{A,B,C,T}
    v::SVector{3,T}
end

"Velocity of A relative to frame B, resolved in basis C."
struct Velocity{A,B,C,T}
    v::SVector{3,T}
end

"Angular velocity of frame A relative to frame B, resolved in basis C."
struct AngularVelocity{A,B,C,T}
    v::SVector{3,T}
end

"Rotation taking vectors resolved in B to vectors resolved in A."
struct Attitude{A,B,T}
    R::SMatrix{3,3,T,9}
end

"Force on A, resolved in basis C.  Note: only two slots -- no reference frame."
struct Force{A,C,T}
    v::SVector{3,T}
end

# Convenience constructors that infer the scalar type.
Position{A,B,C}(v::SVector{3,T})        where {A,B,C,T} = Position{A,B,C,T}(v)
Velocity{A,B,C}(v::SVector{3,T})        where {A,B,C,T} = Velocity{A,B,C,T}(v)
AngularVelocity{A,B,C}(v::SVector{3,T}) where {A,B,C,T} = AngularVelocity{A,B,C,T}(v)
Attitude{A,B}(R::SMatrix{3,3,T,9})      where {A,B,T}   = Attitude{A,B,T}(R)
Force{A,C}(v::SVector{3,T})             where {A,C,T}   = Force{A,C,T}(v)

# ------------------------------------------------------------------ rules --
# Every operation below is a *type rule*. Mismatched frames do not compile.

# Resolving: change of basis. The attitude's source basis must match the
# quantity's basis; the result is re-tagged with the target basis.
Base.:*(R::Attitude{D,C}, p::Position{A,B,C})        where {A,B,C,D} = Position{A,B,D}(R.R * p.v)
Base.:*(R::Attitude{D,C}, v::Velocity{A,B,C})        where {A,B,C,D} = Velocity{A,B,D}(R.R * v.v)
Base.:*(R::Attitude{D,C}, w::AngularVelocity{A,B,C}) where {A,B,C,D} = AngularVelocity{A,B,D}(R.R * w.v)
Base.:*(R::Attitude{D,C}, f::Force{A,C})             where {A,C,D}   = Force{A,D}(R.R * f.v)

# Attitude composition and inversion.
Base.:*(a::Attitude{D,C}, b::Attitude{C,B}) where {B,C,D} = Attitude{D,B}(a.R * b.R)
Base.inv(a::Attitude{A,B})                  where {A,B}   = Attitude{B,A}(transpose(a.R))

# Chasles' relation: r_{A/D} = r_{A/B} + r_{B/D}, bases must agree.
Base.:+(p::Position{A,B,C}, q::Position{B,D,C}) where {A,B,C,D} = Position{A,D,C}(p.v + q.v)

# Same-slot addition (e.g. summing forces on a body).
Base.:+(a::Force{A,C}, b::Force{A,C}) where {A,C} = Force{A,C}(a.v + b.v)

# Transport theorem. The signature *is* the theorem:
#   v_{A/D} = v_{A/B} + omega_{B/D} x r_{A/B} + v_{B/D}
# Wiring the wrong angular rate or the wrong lever arm will not compile.
function transport(v_AB::Velocity{A,B,C},
                   ω_BD::AngularVelocity{B,D,C},
                   r_AB::Position{A,B,C},
                   v_BD::Velocity{B,D,C}) where {A,B,C,D}
    Velocity{A,D,C}(v_AB.v + cross(ω_BD.v, r_AB.v) + v_BD.v)
end

end # module

# ============================================================== demo =======

using .FrameSketch
using .FrameSketch: ECI, ECEF, NED, Body, Position, Velocity, AngularVelocity,
                    Attitude, Force, transport
using StaticArrays
using LinearAlgebra

const Ant = :antenna          # subject tags are plain symbols
const Veh = Body{:vehicle}

println("="^70)
println("1. A correct chain: resolve an ECEF velocity into vehicle body axes")
println("="^70)

v_ant_ecef = Velocity{Ant,ECEF,ECEF}(SA[120.0, -30.0, 4.0])
C_body_ecef = Attitude{Veh,ECEF}(SMatrix{3,3}(1.0I))

v_ant_body = C_body_ecef * v_ant_ecef
println("  ", typeof(v_ant_body))
println("  components = ", v_ant_body.v)

println()
println("="^70)
println("2. Transport theorem: ECEF-relative velocity -> ECI-relative")
println("="^70)

r_ant_ecef  = Position{Ant,ECEF,ECEF}(SA[6.378e6, 0.0, 0.0])
ω_ecef_eci  = AngularVelocity{ECEF,ECI,ECEF}(SA[0.0, 0.0, 7.292115e-5])
v_ecef_eci  = Velocity{ECEF,ECI,ECEF}(SA[0.0, 0.0, 0.0])   # origins coincide

v_ant_eci = transport(v_ant_ecef, ω_ecef_eci, r_ant_ecef, v_ecef_eci)
println("  ", typeof(v_ant_eci))
println("  components = ", v_ant_eci.v)
println("  (y = -30 ECEF-relative + 465.1 from Earth rotation = 435.1, as it should be)")

println()
println("="^70)
println("3. Errors that are now unrepresentable")
println("="^70)

# (a) resolving with an attitude whose source basis does not match
try
    C_ned_eci = Attitude{NED{:vehicle},ECI}(SMatrix{3,3}(1.0I))
    C_ned_eci * v_ant_ecef          # basis ECI != ECEF
catch e
    println("  (a) basis mismatch  -> ", typeof(e))
end

# (b) transport theorem with the wrong angular rate
try
    ω_wrong = AngularVelocity{Veh,ECI,ECEF}(SA[0.0, 0.0, 1.0])
    transport(v_ant_ecef, ω_wrong, r_ant_ecef, v_ecef_eci)
catch e
    println("  (b) wrong omega     -> ", typeof(e))
end

# (c) adding positions whose frames do not chain
try
    r_a = Position{Ant,ECEF,ECEF}(SA[1.0, 0.0, 0.0])
    r_b = Position{Veh,ECI,ECEF}(SA[0.0, 1.0, 0.0])
    r_a + r_b                        # ECEF-relative + ECI-relative
catch e
    println("  (c) broken chain    -> ", typeof(e))
end

println()
println("="^70)
println("4. Cost: the tags erase completely")
println("="^70)

resolve_it(R, v) = R * v
resolve_it(C_body_ecef, v_ant_ecef)                      # warm up
allocs = @allocated resolve_it(C_body_ecef, v_ant_ecef)
println("  allocations for a tagged resolve: ", allocs, " bytes")

full_chain(v, w, r, vo, R) = R * transport(v, w, r, vo)
full_chain(v_ant_ecef, ω_ecef_eci, r_ant_ecef, v_ecef_eci, C_body_ecef)
allocs2 = @allocated full_chain(v_ant_ecef, ω_ecef_eci, r_ant_ecef, v_ecef_eci, C_body_ecef)
println("  allocations for transport + resolve: ", allocs2, " bytes")

println()
println("  sizeof(Velocity{Ant,ECEF,ECEF,Float64}) = ",
        sizeof(Velocity{Ant,ECEF,ECEF,Float64}), " bytes (a bare SVector{3,Float64} is ",
        sizeof(SVector{3,Float64}), ")")
println()
