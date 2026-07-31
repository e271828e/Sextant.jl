# GNC Modeling & Simulation Framework — Initial Design

Goal: constrain the solution space for a GNC-oriented modeling and simulation
framework until it can be decomposed into quasi-orthogonal design axes.

## Pending Questions

Deferred to the axis that owns them, not blocking decomposition.

- **Fault injection model** (Axis 2 / Axis 6): are faults components,
  parameter overrides, or a scheduled interception layer? Motivated by (b)
  but never designed here.
- **Verification and traceability** (Axis 6): does the framework link runs
  to requirements, and emit test evidence? Determines whether provenance
  records need a requirements field.
- **Integrator selection and stiffness on the RT path** (Axis 3): the
  fixed-step reference configuration must survive stiff couplings — the
  "Kraken" lesson from Q3d.
- **Should the scheduler know about clocks?** (Axis 3): if a 100 ppm-fast
  oscillator makes a task fire 100.01 times per true second, two avionics
  boxes drift apart and their tasks slide relative to one another — the
  mechanism behind real integration defects (sample aliasing, command/
  measurement skew, missed bus slots). Modeling it requires firing tasks on
  *indicated* time, which collides with Q5's static compiled schedule.
  Current lean: true-time scheduling by default, with per-computer clock
  drift as an optional **perturbation of scheduled instants** rather than
  full dynamic rescheduling. Deliberately not settled here.
- **Package and repository structure** (all): one repo with subpackages, or
  separate registered packages? Interacts with the satellite-package
  decision in Q9b and the domain-library split in Axis 9.
- **Project name.**

## Answered Questions

- **Q1: Primary job and user?** Flight software validation environment (b) is
  primary: wrap GNC code under test in a high-fidelity truth environment —
  closed-loop sim, fault injection, verification, eventually HIL. Long-term
  goal: reusable open-source framework (c). Algorithm design/analysis features
  (a) come along for the ride via language choice.
- **Q2: Scope and anchor use cases?** **Physics-agnostic core**: the engine
  knows nothing about domain physics; it provides machinery for modeling,
  simulation (headless and pseudo-real-time), and IO (joysticks, networking,
  GUI). Domain knowledge lives in libraries. Two priority domains, each with
  a concrete case study acting as requirements donor:
  1. *Atmospheric flight* — a general-aviation aircraft retrofitted with a
     fly-by-wire FCS and full autopilot. Stresses the execution/IO side:
     real-time pacing, pilot-in-the-loop, joystick, GUI, actuator loops.
  2. *Inertial navigation & sensor fusion* — an INS aided by celestial
     navigation. Stresses the representation side: rigorous time scales,
     ECI/ECEF transformations, singularity-free kinematics and geodesy,
     stochastic sensor error models, estimation.
  The orthogonality of the two stressors is the mitigation against the
  "generic core that fits no domain" failure mode.

- **Q3: What is a "model" to the core?** **Causal, port-based components**
  (the Simulink / Trick / Basilisk family): typed input and output ports,
  continuous state with a derivative function, discrete state with an update
  function and a rate. Composition is explicit wiring; the core sorts the
  dataflow graph, detects algebraic loops, and integrates the assembled
  system while firing discrete updates on schedule.
  - Rejected: *acausal / equation-based* (Modelica, ModelingToolkit.jl) —
    GNC loops are naturally causal, the code under test is an opaque causal
    block by definition, and symbolic machinery fights both architectural
    invariants. Door left open to importing MTK-built plant models as
    compiled causal blocks.
  - Rejected: *minimal core* (raw DifferentialEquations.jl + callbacks) —
    abdicates composition, swappability, and IO, which are the product.
  - **Q3a: Who integrates?** One **global** integrator over the assembled
    continuous state. Variable-step for headless Monte Carlo, fixed-step for
    the real-time path. (Rejected: per-component local integration —
    accuracy suffers at coupling boundaries.)
  - **Q3b: Is wiring static?** **Yes** — declared once at construction so
    the schedule is compiled, type-stable, and allocation-free. Refined
    below to *statically declared, dynamically activated*.

- **Q3c: Do the two case studies cover a staged ballistic vehicle?** Not
  quite — ~80%. The pair covers the atmospheric-flight stack and the
  rigorous frames/geodesy/IMU-error stack. Gaps found, and their impact:
  - *Library gaps (cheap, expected):* aerodynamics across Mach 0–25 rather
    than subsonic, aerothermal effects, higher-fidelity gravity. New content
    in domain libraries; the core is untouched.
  - *Core gap — variable mass:* neither anchor has meaningful mass-property
    evolution, so both would happily accept mass as a **parameter**. A
    vehicle whose mass, CoM, and inertia tensor change by an order of
    magnitude requires mass properties to be **state**. Cheap now,
    expensive later.
  - *Core gap — dynamic range/stiffness:* one run spanning boost, long
    coast, and reentry covers ~4 orders of magnitude in timescale. This
    *supports* the global-integrator choice (variable step + tight event
    detection) rather than contradicting it.
  - *Core gap — staging:* separation is a discontinuous change in model
    **structure**, not just state. **Resolution: static topology is defined
    as "statically declared, dynamically activated."** The compiled graph
    contains every body and component that may ever exist; events toggle
    activation flags and hand off state, never allocating or rewiring.
    Preserves fixed state layout, compiled schedule, and the allocation-free
    hot path. Generalizes to store release, deployable appendages, and
    lander descent stages.
  - **Decision:** adopt a **staged ascent (sounding rocket / launch vehicle)
    as a paper probe** — never implemented, but every core design decision
    is checked against it. Its job is to catch cases where the two anchors
    happen to share an assumption that a third case violates.

- **Q3d: Lessons from Kerbal Space Program's engine?** KSP 1 (Unity/PhysX)
  uses patched conics for orbits, a "rails vs physics" split (distant
  vessels propagate analytically; nearby ones unpack into PhysX rigid-body
  assemblies at fixed 50 Hz), vessels as trees of parts joined by breakable
  physics joints, a floating origin ("Krakensbane") to survive single-
  precision at large coordinates, and `PartModule` entity-component
  extensibility over a shared blackboard. Transferable:
  - **Multi-mode propagation generalizes the activation flag.** The
    rails/physics split is the same mechanism as Q3c's activation, one level
    up: each body is in a **propagation mode** — `full` (integrated in the
    global state), `reduced` (analytic or large-step), `frozen`, or
    `inactive`. Spent boosters, coasting midcourse objects, and secondary
    vehicles need not be integrated at full rate. *Caveat:* KSP's transitions
    are unsound (state discarded, Kepler/PhysX mismatch). Here every mode
    transition must be a documented, conservative contract with characterized
    error.
  - **Fixed physics step decoupled from render/input rate** (accumulator +
    interpolated display) — adopt wholesale for the pilot-in-the-loop FBW
    case. GUI and joystick polling must not dictate the integration step.
  - **Time warp refines the pluggable clock**: the pacing controller exposes
    a *rate multiplier*, not a binary paced/unpaced switch; high rates may
    demote bodies to cheaper propagation modes.
  - **Precision hygiene**: Float64 dissolves KSP's specific problem, but the
    lesson survives — every state carries an explicit **origin and frame**,
    and quantities may be expressed in local/relative frames (critical for
    lever arms and relative navigation in the INS case). Corollary: the core
    should be **generic over the scalar type**, which also buys AD-through-
    the-sim and Float32 comparison runs against embedded arithmetic.
  - **Checkpoint/restore**: snapshot full sim state and resume, to reproduce
    a failure without rerunning the whole scenario. Nearly free given static
    topology — a copy of the continuous state vector plus discrete state.
  - **Hierarchical composition**: users think of a vehicle as a tree of
    subassemblies, so composite components should be expressible even though
    the compiled schedule is flat.

  Rejected: patched conics in the core (a gameplay trade; useful only inside
  guidance algorithms as an initial guess — a domain-library concern);
  game-grade penalty joints for structural flex (wrong mechanism, but flexible
  -body dynamics — bending modes vs control bandwidth — must not be
  precluded later); single precision; symplectic Euler as the only
  integrator; `PartModule`'s shared mutable blackboard (antithesis of the
  explicit port graph). Cautionary note: stiff couplings + fixed timestep +
  large coordinates is where interactive simulators explode ("the Kraken"),
  and the real-time path is fixed-step by necessity — integrator and step
  selection under stiffness is a real concern for that axis.

- **Q4: The boundary to the code under test.** The framework must support
  **prototyping a GNC unit in native Julia, then swapping in an equivalent
  C or Rust implementation and validating it on exactly the same harness.**
  Consequences:
  - **The boundary is the C ABI, not "C".** Rust (`extern "C"`,
    `#[repr(C)]`), C, C++, and Ada-with-C-bindings are all producers of the
    same interface, so there is *one* interop path. The contract is "a
    C-ABI shared library conforming to a declared unit spec."
  - **Fidelity ladder as transport variants of one interface.** In-process
    `ccall` SIL is the design center; separate-process IPC (foreign build
    system, crash isolation, emulated target) and external hardware over a
    bus are transports behind the same component-facing API. This buys the
    SIL → PIL → HIL progression nearly free.
  - **Determinism is a hard requirement, not a nice-to-have.** "Same
    harness" is meaningless unless runs are bit-reproducible; otherwise a
    Julia-vs-C discrepancy cannot be attributed. Therefore **differential
    testing is a first-class framework feature**: run two implementations of
    one unit spec against one scenario, compare with declared tolerances,
    report first divergence and its timestamp. Constrains RNG design — every
    stochastic element needs an independently seeded, reproducible stream
    that does not shift when unrelated components are added or reordered.
  - **Unit spec entry points:** `init`, `step`, and — to preserve
    checkpoint/restore — `get_state` / `set_state`. The code under test owns
    internal state the framework cannot see (filter covariance, integrator
    accumulators, mode variables), so checkpointing must degrade gracefully
    to deterministic replay from t=0 when a black-box implementation does
    not provide serialization. Decided now because widening a contract later
    is expensive.
  - **Accepted tradeoff:** for the Julia prototype to be a faithful oracle,
    it must be written in the *shape* of the eventual C — fixed rate,
    explicit state, allocation-free — costing some idiomatic expressiveness.
    The honest slogan is "prototype in a disciplined subset," not
    "prototype freely, then translate."

- **Q4b: Where is the signal cut?** **Signal level by default** — the
  framework hands the code under test engineering-unit values — with an
  optional **bus-level adapter** (raw counts, quantization, packing into
  1553 words / CAN frames / ADC counts) as a separable downstream stage.
  Rationale: sensor models naturally produce engineering units, and packing
  is separable. The bus-level path exists because unit, scaling, and
  byte-order defects in the flight software's I/O layer are a mission-
  killing defect class that a signal-level cut cannot exercise.

- **Q5: Time and scheduling model.**
  - **Harmonic rates.** Components declare a rate equal to the base rate
    divided by an integer (e.g. 400/100/50/1 Hz off a 400 Hz base). The
    schedule repeats over a **major frame** (least common period) subdivided
    into **minor frames**. The full firing order is computed once at
    construction; the hot loop is an allocation-free walk over a precomputed
    table. Non-harmonic rates may be allowed headless, but are rejected
    under real-time pacing.
  - **Discrete times are integration breakpoints.** The global integrator
    advances exactly to the next scheduled discrete time and never steps
    across one, preserving accuracy through injected discontinuities and
    keeping execution deterministic.
  - **Headless / real-time equivalence: the middle path.** The **fixed-step
    configuration is the reference**, and it is bit-identical to the
    real-time path. Variable-step integration with zero-crossing
    root-finding is available and encouraged for exploration, trade studies,
    and long coast phases. **Any run designated as verification evidence
    uses the fixed-step reference configuration.** Rationale: keeps the fast
    exploratory workflow without letting verification results depend on a
    configuration the real-time rig cannot reproduce.
    - Rejected: *strict equivalence always* — would impose the RT path's
      limitations (fixed step, events only at step boundaries) on overnight
      Monte Carlo, where variable step is a large win.
    - Rejected: *unconstrained divergence* — "same harness" acquires a
      footnote, and irreproducible failures erode trust in a validation
      environment.

- **Q6: Latency modeling.** **Zero latency when unspecified.** Delays are
  **first-class components** inserted explicitly wherever desired, rather
  than per-unit latency metadata interpreted by the scheduler.
  - Consequence: algebraic loop detection does real work (sensor → FSW →
    actuator → dynamics can close within a frame), and a delay component is
    the standard remedy — the Simulink pattern.
  - Accepted tradeoff: forgetting a delay fails *optimistically* (flattering
    phase margins). Bought in exchange: latency is visible in the wiring
    rather than hidden in metadata, and it composes like any other
    component. The scheduler stays simpler (no deferred-write machinery).
  - Retained distinction: measured execution time of real code is
    **budget verification** (instrumentation that reports/fails when the
    implementation exceeds its declared budget), never an input to sim
    timing — feeding it back would make results host-load-dependent and
    destroy determinism.

- **Q6b: Clocks — settled by the GNSS thought experiment.** Modeling a GNSS
  constellation with satellite clock errors forces four things, three of
  which are core additions:
  1. **Clocks.** A pseudorange *is* `c·(δt_rx − δt_sat)` plus geometry; if
     timestamps were true simulation time the entire GNSS error budget would
     vanish. **Clock-indicated time is therefore the timestamp domain for
     everything the code under test sees; true time is reserved for truth
     models and the integrator.** (The celestial-nav anchor needed this
     quietly; GNSS makes it undeniable.)
     - *Revised — an earlier draft called clocks "first-class entities",
       which overstated it.* **A clock is a sensor whose measurand is time**:
       truth in, stochastic error applied (Allan-variance random walks,
       quantization, relativistic eccentricity terms), belief out. It is an
       ordinary component in an ordinary domain library, and it fits the
       existing truth/belief pattern with no new mechanism.
     - Two requirements a plain port-output component does not meet, and
       which the interface must therefore state:
       (a) **Provider-queryable history.** A port carries only a current
       value, but a receiver needs satellite *k*'s clock reading at a
       sub-frame past transmission instant located by an implicit solve. Not
       fixable with a delay component (the offset is state-dependent and
       sub-frame). Resolution: clocks live on the **provider** side (Axis 4)
       as well as the port side — the same resolution as ephemerides, for
       the same reason.
       (b) **Invertibility.** The forward map is true → indicated. Anything
       *scheduled in indicated time* needs the inverse: a 100 Hz task on its
       own oscillator fires at true instants `clock⁻¹(k/100)`, and a GNSS
       receiver steers measurement epochs to its own clock. The map is
       monotone with a small perturbation, so inversion is cheap by
       iteration — but it must be exposed, not just implied.
  2. **Providers: a second data-access mode alongside ports.** The port
     graph is instantaneous — it cannot express "satellite 7's state at a
     sub-frame past instant determined by an implicit light-time solve
     involving my own position." **Providers** are services queryable at
     arbitrary times rather than wired: ephemerides, gravity fields,
     atmosphere, magnetic field, star catalogs — functions of time and
     position, not stateful wired components. A provider may be backed by an
     analytic model, a tabulated file, or an interpolatable history buffer
     recorded from a simulated body. That last option is the propagation-mode
     idea (Q3d) reappearing: 31 GPS satellites need not be integrated bodies.
  3. **Ports may carry bounded collections with validity counts.** Satellite
     visibility varies, so the receiver consumes a variable-length
     measurement set; wiring N fixed ports fights static topology. Resolution
     consistent with Q3c: a port typed as a fixed-capacity array plus a
     count — declared at maximum size, populated to current cardinality.
     Allocation-free and statically laid out. Generalizes to tracked
     features, detected targets, and visible stars.
  4. **Truth/belief separation should be structural, not conventional.** The
     code under test must consume only a *belief* view — corrupted
     measurements and corrupted auxiliary data (e.g. broadcast ephemeris and
     clock corrections, which differ from truth by modeled residuals) — and
     never truth. Since "the filter is accidentally cheating" is among the
     most common closed-loop simulation bugs, truth access should be a
     capability FSW-facing components structurally lack, not a discipline
     people are asked to maintain. The sensor model is the sanctioned bridge
     from truth to belief; auxiliary-data corruption is the same pattern
     applied to something other than a direct measurement.

- **Q7: Type system for quantities and frames.**
  - **Units: not typed.** Strict SI internally (radians for angles);
    conversion happens explicitly and only at IO boundaries, where knots,
    feet, and degrees belong. Rationale: Unitful must be stripped at the C
    ABI boundary anyway — exactly the seam where unit bugs would be caught —
    so the cost is paid where the benefit is lost; and stacking Unitful with
    StaticArrays, DiffEq, and ForwardDiff is where compile times and error
    messages degrade.
  - **Frames: typed, in the full three-slot variant.** Notation is
    Groves-style `x^C_{A/B}`: subject A, reference frame B, resolving basis
    C. Key simplification: **the "relative to" slot is a frame, not a
    point** — a frame carries origin, basis, and its own motion, so
    "relative to frame B" fixes both the reference point and the
    differentiating rotation, collapsing an apparent fourth slot.
  - Each quantity carries only the slots it needs: `Position`, `Velocity`,
    `AngularVelocity` take three; `Attitude` two (source and target basis);
    `Force` two (subject and basis — a force has no reference frame). Frames
    are singleton types; subjects are symbols.
  - **Payoff: theorems become signatures.** `transport(v_AB, ω_BD, r_AB,
    v_BD) -> Velocity{A,D,C}` has an argument list that *is* the transport
    theorem; a wrong angular rate or a lever arm from the wrong origin fails
    to compile rather than producing a plausible number.
  - **Verified cost (see `frames_sketch.jl`, runnable):** 0 bytes allocated
    for a resolve and for a full transport+resolve chain;
    `Velocity{...,Float64}` is 24 bytes, identical to the bare
    `SVector{3,Float64}` it wraps. Tags erase entirely, so they pass through
    `ccall` and the flat state vector without ceremony, and ForwardDiff duals
    flow through the scalar parameter.
  - **Honest costs:** position-dependent frames must be parameterized
    (`NED{P}` — NED at the vehicle ≠ NED at a ground station);
    runtime-chosen frames (a scenario file saying "log in NED") need a
    function-barrier escape hatch in the logging layer, acceptable because
    frame choice happens at construction, not in the loop; error messages are
    ugly before they are informative (mitigate with
    `Base.Experimental.register_error_hint`); specialization grows with
    distinct combinations — comfortable at hundreds, felt at thousands.
  - **Effort: ~500–1000 lines including tests.** Fully separable axis — no
    dependency on scheduler, FSW boundary, or integrator — so ergonomics can
    be judged in isolation before anything commits to it. Also the most
    legible differentiator for the open-source goal: a newcomer learns the
    notation from the type signature.

- **Q8: Scenario description and configuration.** **Split: model composition
  in code, run configuration in data.** Wiring — which components exist and
  how they connect — is a Julia function, benefiting from the typed frames.
  Everything that varies between runs of the same model — initial
  conditions, parameter values, dispersions, seeds, duration, fault
  schedules, output selection — lives in a data file the construction
  function consumes.
  - **Deciding criterion:** *does it vary between runs that must be
    compared?* No → model, typed code. Yes → run, data. This also puts the
    Monte Carlo boundary in the natural place: one model function, N
    generated configs.
  - Drawbacks of pure code-as-scenario that motivated the split: a script is
    not a value, so two scenarios cannot be compared without running them;
    determinism degrades from an enforceable property to a discipline (the
    same argument that made truth/belief separation structural); a failing
    Monte Carlo case cannot be reduced to a standalone replayable artifact;
    scenario-space search must emit source text; non-Julia consumers (report
    generators, traceability tools, CI sharding, dashboards) are locked out;
    no schema means no input validation, no autocompletion, and no generated
    documentation — and for the open-source goal a schema *is* the cheapest
    documentation available; sharing a repro case means sharing executable
    code.
  - Drawbacks of pure data-as-scenario that motivated keeping code: a
    constellation or a subassembly tree is a loop, and expressing that in
    TOML reinvents a bad programming language; typed frames exist only in
    code, so a config-supplied frame must cross a runtime→type barrier —
    which should happen in one known place, not smeared everywhere.
  - **Adopted with it:** (i) every run emits a **provenance record** —
    resolved config, package versions, model git SHA, seeds — because "which
    exact thing produced this plot" is always asked later and is cheap now,
    impossible afterwards; (ii) **dispersions are first-class in the config
    schema** (a parameter declared normal with a given sigma) rather than
    generated externally, so the campaign definition is itself archivable
    and the sampling reproducible.
  - **Concrete trap, independent of this decision:** Julia does not guarantee
    `rand` stream stability across minor releases. The framework must use a
    frozen RNG (StableRNGs.jl or a pinned in-framework generator), never
    `Random.default_rng()`, or archived evidence silently changes on upgrade.

- **Q9: Interactive IO vs determinism.** A human at a joystick is not a
  function, so a pilot-in-the-loop session is inherently irreproducible.
  **Resolution: external input is a recorded trace.** Every external input
  channel is sampled at a defined rate and recorded as a timestamped trace
  alongside the run. A live session is non-deterministic exactly once;
  replaying the trace makes it fully deterministic and bit-identical
  thereafter. The pilot's session becomes a scenario artifact — attachable
  to a bug report, checkable into a regression suite, runnable headless in
  CI. Interactivity and determinism are separated in time rather than traded
  off. Framework guarantee: *every run is reproducible; live runs become
  reproducible the moment they end.*
  - **Network IO gets the same treatment**, with the accepted limitation
    that recording a *peer's* messages and replaying them as a stub
    validates the sim side, not the peer.

- **Q9b: GUI — built-in or external?** **Both: a lightweight optional
  built-in GUI (CImGui.jl), with sophisticated GUIs as external IO
  devices.**
  - *Why immediate mode fits:* no retained widget tree — state lives in the
    application, so there is no model-view synchronization problem. The GUI
    is a projection of sim state rebuilt each frame, which is the right
    shape for a simulator (unlike Qt/GTK retained-mode).
  - *Synergy with static topology:* component set, port list, and state
    layout are known at construction, so the framework can **auto-generate
    an inspector** — every port and parameter browsable, tunable, plottable
    — with no per-model UI code. Combined with the Q8 config schema, any
    model gets a debug UI for free. Significant adoption feature for (c).
  - *Hard caveat:* **Julia's GC is stop-the-world across threads**, so
    running the GUI on a separate thread does not isolate the sim — a GUI
    allocation triggering collection pauses the sim thread. An immediate-mode
    GUI redrawing at 60 Hz with interpolated labels allocates readily.
    This threatens **jitter only, not determinism** (the GUI is a view plus
    an input source, and inputs are recorded per Q9). Framed as a tier
    choice: **interactive tier** (in-process GUI, relaxed jitter guarantees)
    vs **real-time tier** (headless or out-of-process, tight jitter).
    Parallels the Q5 reference-configuration distinction.
  - **Architectural condition:** the built-in GUI must be a *client of the
    same observation interface* an external GUI uses, never a privileged
    insider. Consequences: nothing in the core is ImGui-shaped; the
    dependency is swappable or droppable; both can run simultaneously; and
    the same visualization code drives a live run, a replay, or a recorded
    log without knowing which.
  - **Packaging:** a separate satellite package, not a core dependency —
    CImGui pulls in GLFW/OpenGL binaries that headless CI and server
    deployments must never see. This also contains maturity risk (bindings
    to a fast-moving C++ library are the likeliest thing here to rot; behind
    a stable interface, rot is a swap rather than a rewrite).

- **Q10: Data and logging model.** **Log everything by default, at declared
  per-signal decimation rates**, with the selection living in the run config
  (Q8) so it is archived alongside the run. Static topology makes
  log-everything feasible because the framework already knows every port and
  state variable; the signal you did not think to record is invariably the
  one you need.
  - **Format: Arrow.** Native Julia support, columnar layout suited to time
    series, zero-copy memory-mapped reads, and readable directly by Python,
    R, and DuckDB with no Julia installation — decisive given the non-Julia
    consumers argument in Q8. (HDF5 considered: more traditional in
    aerospace, but brings a C library dependency and weaker analytical
    tooling. No legacy constraint applies since this starts from scratch.)
  - **One table per rate group** — multi-rate data does not fit a single
    table without wasteful null padding.
  - **Discrete events get their own stream** — mode transitions, fault
    activations, staging, limit violations are sparse records, not a column
    that is null 99.9% of the time.
  - **Provenance embedded in schema metadata**, so a log is self-describing:
    given the file alone, you can answer what produced it.
  - **RT-safe write path:** preallocated ring buffers with a background
    writer that operates strictly on preallocated buffers — the Q9b GC
    caveat applies, since an allocating writer thread pauses the sim thread.
    Constrains buffer design, so decided now rather than tuned later.
  - **Unification:** the Q9b observation interface and the log format share
    one schema. A GUI on a live sim, a GUI replaying a recording, and an
    analysis script reading a file all consume the same thing over different
    transports — live observation is "the log, streamed"; a log is
    "observation, recorded." Collapses three interfaces into one.

- **Q1b: Language?** Julia. Rationale: code under test is hosted via `ccall`
  (no binding layer); SciML/DiffEq, distributed Monte Carlo, and AD through
  the sim are differentiators no C++ framework offers; solo development
  velocity is the survival constraint. Accepted liabilities: soft real time
  only (GC), deployment friction, smaller contributor pool vs C++/Python.
  Prior art: Basilisk (C++/Python), NASA Trick (C/C++), 42 (C), nyx (Rust).
  **Architectural invariants adopted now (not retrofittable):**
  1. The real-time-capable path must be allocation-free (testable via
     `@allocated` in CI).
  2. The framework core must not assume it owns the clock — scheduling is
     pluggable (as-fast-as-possible / soft-RT paced / externally clocked).

## Design Axes

### Cross-cutting invariants

These are not axes; they are constraints every axis must respect. They were
adopted because none is retrofittable.

1. **Physics-agnostic core.** The core knows nothing about domain physics.
   If a core abstraction mentions orbits, airfoils, or gravity, it is
   misplaced.
2. **Allocation-free real-time path.** Testable via `@allocated` in CI, so
   "the RT path allocates zero bytes" is a requirement with a test, not an
   aspiration.
3. **The core does not own the clock.** Pacing is pluggable:
   as-fast-as-possible, soft-real-time at a rate multiplier, or externally
   clocked.
4. **Bit-reproducibility.** A run is a pure function of (model function,
   resolved config, framework version). Live interactive runs achieve this
   by input-trace recording (Q9).
5. **Truth/belief separation is structural.** The code under test can only
   reach a belief view; truth access is a capability it does not have.
6. **Static topology, dynamic activation.** Everything that may ever exist
   is declared at construction; events change activation and propagation
   mode, never structure.

### The axes

**Axis 1 — Quantity & Frame Algebra.** Typed three-slot quantities
(`x^C_{A/B}`), quantity types with only the slots they need, operator rules,
attitude representation, the transport theorem, SI-internal convention.
*No dependencies; sketch already exists (`frames_sketch.jl`), ~500–1000 LOC.
Start here.*

**Axis 2 — Component & Composition Model.** What a component is: typed
ports (including bounded collections with validity counts), continuous state
with derivative, discrete state with update and rate, parameters. Graph
construction, topological ordering, algebraic loop detection, delay
components, hierarchical composites, activation and propagation modes, the
truth/belief capability split. *Depends on Axis 1.*

**Axis 3 — Time, Scheduling & Execution.** Harmonic rates, major/minor
frames, schedule compilation to an allocation-free table walk. Global
integrator, discrete times as breakpoints, fixed-step reference
configuration vs variable-step exploration, event detection. The clock
abstraction (true time vs indicated time). Pluggable pacing. *Depends on
Axis 2; tightly coupled to it — state and rate declarations determine what
the scheduler can compile.*

**Axis 4 — Providers & Environment Services.** The second data-access mode:
services queryable at arbitrary time and position rather than wired. Frame
transformation registry, ephemerides, gravity, atmosphere, magnetic field,
star catalogs. History buffers and interpolation; provider backing for
reduced propagation modes. *Depends on Axis 1, loosely on Axis 3.*

**Axis 5 — The Code-Under-Test Boundary.** Unit spec (`init`, `step`,
`get_state`, `set_state`), C ABI interop and struct layout discipline,
transports (in-process / IPC / hardware), differential testing harness,
budget verification instrumentation, signal-level default with bus-level
adapter. *Depends on Axis 2; coupled to Axis 3 via tiers and budgets.*

**Axis 6 — Configuration, Scenarios & Provenance.** Config schema and
validation, the model-in-code / run-in-data split, dispersions as
first-class entities, frozen RNG and seed-stream design, provenance records,
Monte Carlo campaign driver, checkpoint/restore. *Depends loosely on Axis 2.*

**Axis 7 — Observation, Logging & Data.** The single schema shared by live
observation and recorded logs. Arrow output, rate groups, event stream,
embedded provenance, RT-safe preallocated write path. *Depends on Axes 2
and 3.*

**Axis 8 — External IO & Interactivity.** Input channels with trace
recording and replay, joystick and network transports, the built-in ImGui
client as a satellite package, the auto-generated inspector, interactive
tier vs real-time tier. *Depends on Axis 7 (shares its schema) and Axis 6
(traces are run artifacts).*

**Axis 9 — Domain Libraries.** Where the anchors live, and the proof the
core is honest. Two sub-libraries: the atmospheric flight stack (aero
model, atmosphere, actuators, the GA aircraft) and the navigation stack
(geodesy, time scales, IMU error models, celestial observation, GNSS).
*Depends on all core axes; splits cleanly into two independent efforts.*

### Suggested order

Axis 1 → Axis 2 → {3, 4, 5 in parallel} → {6, 7} → 8 → 9. Axis 1 is
fully independent and can be validated for ergonomics before anything
commits to it.

## Glossary

- **GNC** — Guidance, Navigation, and Control.
- **Core** — the physics-agnostic engine: modeling formalism, scheduling,
  integration, IO, logging. Contains no domain physics.
- **Domain library** — swappable package supplying physics: environment
  models, vehicle dynamics, sensors, actuators. Depends on the core; the
  core never depends on it.
- **Component** — the unit of modeling: typed input ports, output ports,
  optional continuous state with a derivative function, optional discrete
  state with an update function and a rate.
- **Port** — a typed, named connection point on a component. Wiring connects
  an output port to an input port; the core sorts the resulting dataflow
  graph.
- **Causal (model)** — a component whose outputs are an explicit function of
  its inputs and state (signal flows in a fixed direction). Contrast
  *acausal*, where a component states equations and a symbolic compiler
  assigns causality globally.
- **Static topology** — the wiring, component set, and state-vector layout
  are fixed at construction time. Precisely: *statically declared,
  dynamically activated* — everything that may ever exist is declared up
  front, and events change activation, never structure.
- **Propagation mode** — the fidelity/cost level at which a body is advanced:
  `full` (integrated in the global state), `reduced` (analytic or
  large-step), `frozen` (state held), `inactive`. Activation is the
  degenerate case.
- **Paper probe** — a scenario deliberately never implemented, used only to
  test design decisions against a case the anchor case studies don't cover.
  Current probe: staged ascent (sounding rocket / launch vehicle).
- **Anchor case study** — a concrete application that acts as requirements
  donor and is actually implemented. Currently two: the FBW general-aviation
  aircraft and the celestial-aided INS.
- **Real-time path** — the subset of framework code that may execute under
  soft-real-time pacing. Required to be allocation-free.
- **SIL / PIL / HIL** — software-, processor-, and hardware-in-the-loop:
  successive fidelity levels for the code under test, from compiled code
  running in the sim process, to code on the target processor, to real
  hardware on a real bus.
- **Code under test** — the GNC software being validated, as distinct from
  the truth models simulating the world it perceives.
- **Unit spec** — the implementation-independent contract a piece of code
  under test conforms to: input and output types, rate, and the entry points
  `init`, `step`, `get_state`, `set_state`. Satisfiable by a native Julia
  component or any C-ABI shared library.
- **Differential testing** — running two implementations of one unit spec
  against one scenario and comparing outputs against declared tolerances,
  reporting the first divergence and its time.
- **Major frame / minor frame** — the schedule's repeat period (least common
  period of all declared rates) and its subdivisions. The firing order
  within them is computed once at construction.
- **Reference configuration** — the fixed-step setup that is bit-identical
  to the real-time path; required for any run used as verification evidence.
- **Provider** — a service queryable at arbitrary times and positions rather
  than wired into the port graph (ephemerides, gravity, atmosphere, star
  catalogs). The second data-access mode alongside ports.
- **Clock** — a sensor whose measurand is time: it maps true simulation time
  to indicated time under a stochastic error model. Ordinary component, with
  two extra interface requirements — its history must be provider-queryable
  at arbitrary past instants, and the map must be invertible. Every
  timestamp visible to the code under test is clock-indicated, never true.
- **Indicated time** — what a particular clock reads. Contrast **true time**,
  the simulation's own time coordinate, available to truth models and the
  integrator but never to the code under test.
- **Truth view / belief view** — the actual state of the simulated world
  versus the corrupted picture of it available to the code under test.
  Sensor models are the sanctioned bridge; the separation is enforced
  structurally.
- **Budget verification** — instrumentation that measures real code's
  execution time and reports or fails when it exceeds its declared latency
  budget. Never feeds back into simulation timing.
