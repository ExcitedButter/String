// The components of the fluid cells (doc/aero-s2-spec.md section 4.4, P6; CM sections 3.6, 5.5, 7.3): the INTERIOR leaf
// cells connected through open faces, labelled by minimum-label propagation; their table (cells, the open flag, the wall
// area A_W, the adjacency through shared walls, each wall's two components); and the recentring of a channel per
// component, which replaces the projection's global pure-Neumann recentring on a grid that has components. A device
// header of air: air's .cu files and Cirrus's PoissonSolver.cu (ReCenterLeafVoxels) include it; a test_air_* test does
// not (src/air/README.md, Tests).
//
// Open faces. Two leaf cells are neighbours across an open face when neither is NEUMANN and the face is not a wall (the
// owner's wall bit, src/air/wall_block.cuh, clear; a wall's conductance is the Robin term's, not the open operator's). A
// leaf cell next to a ghost tile has the coarse leaf cell that the ghost cell stands for (its parent) as its neighbour,
// and that coarse cell has the fine cells as its neighbours: the leaf operator's couplings across levels, which no wall
// crosses (S2 P2). A component with an open face to a DIRICHLET cell is open; one without is a pocket (CM section 3.6).
//
// The labelling (LabelComponents). The leaf cells are indexed like air::LeafCells (air_test_hooks.h): leaf serial s
// (the leaf tiles in the grid's order, level by level) x 512 + cell offset. Each INTERIOR cell starts with the key
// (closed << 31) | its index, closed = 0 when the cell has an open face to a DIRICHLET cell: the open flag rides in the
// key, so the minimum carries it. A pass (one kernel, a block per leaf tile) takes each cell's minimum over its
// neighbours in other tiles from the previous pass's keys (double-buffered, so a pass's result and the pass count do not
// depend on the order the blocks run in), then iterates "key := minimum over the open faces" inside the tile, in shared
// memory, to convergence; passes repeat until one changes no key. A component's cells then hold the minimum of its
// initial keys: the open components' keys are below every pocket's. Compaction numbers the keys in ascending order, so
// the open components are 0 ... n_open - 1 and the pockets n_open ... n - 1, each set in the order of its components'
// representative cells. No float atomics: the passes are deterministic, the sort is a stable radix sort.
// S7 A10 (the plan's Task 9): the passes run on the device, as a CUDA graph with a conditional WHILE node (air::WhileGraph): each
// pass picks its input buffer from a parity word on the device, a one-thread kernel after it counts the pass, flips the parity and
// decides on the device whether another pass runs (a key changed and fewer than pass_cap passes); no host round trip a pass. The
// pass count and the cap's verdict go into the step's record, read at the step's end (air_step_record.h). The host-checked loop of
// 83a5db6 stays as the test-only crosscheck (air::kCheckLabelling, P-R11). The labelling is never skipped (ruling R21).
#pragma once
#include "PoissonGrid.h"   // HADeviceGrid<Tile>, Tile, HATileInfo
#include "air_crosscheck.h"    // air::Crosscheck: kCheckLabelling's counts (S7 P-R11)
#include "air_graph.h"         // air::WhileGraph: the labelling's passes as a conditional-while graph (S7 A10)
#include "air_step_record.h"   // air::StepRecord: the links' error words (S7 A2), the passes and the cap's error (A10)
#include "air_types.h"     // air::Component, air::Wall
#include <cstdint>
#include <string>
#include <thrust/device_vector.h>
#include <tuple>
#include <utility>
#include <vector>

struct WallBlock;   // src/air/wall_block.cuh

constexpr uint32_t kNoComponent = 0xFFFFFFFFu;   // the label of a non-INTERIOR cell
constexpr int kComponentPassesWarn = 200;        // a labelling with more passes logs a Warn
constexpr int kSumChunk = 4096;                  // the most cells of one chunk of the recentring's sums (RecentrePerComponent)

// a leaf tile's neighbours across its six sides, side d = 2 axis + (1 for the + side): x-, x+, y-, y+, z-, z+
enum TileLinkKind : int8_t {
    kLinkNone = 0,     // the domain's boundary
    kLinkSame = 1,     // a leaf tile of the same level: tile[d][0]
    kLinkCoarse = 2,   // a ghost tile: its parent, a leaf tile one level coarser, tile[d][0]
    kLinkFine = 3      // a non-leaf tile: its children, leaf tiles one level finer, tile[d][child index x + 2y + 4z]
};
struct TileLinks {
    int8_t kind[6];
    int tile[6][8];   // leaf serials, -1 where there is none (a child of a kLinkFine neighbour that is not a leaf)
};

// the components of one grid, built by LabelComponents (device arrays)
struct ComponentIndex {
    thrust::device_vector<uint32_t> label;     // per leaf cell (leaf serial x 512 + offset): its component 0 ... n - 1, kNoComponent for a non-INTERIOR cell
    thrust::device_vector<int> cell_order;     // the INTERIOR leaf cells (leaf serial x 512 + offset) sorted by component, ascending within one
    thrust::device_vector<int> cell_comp;      // per entry of cell_order: its component (ascending)
    thrust::device_vector<int> seg_offsets;    // n + 1: component k's cells are cell_order[seg_offsets[k] .. seg_offsets[k + 1])
    // the chunks of the recentring's sums: each component's span of cell_order cut into chunks of at most kSumChunk cells,
    // chunk j being cell_order[chunk_offsets[j] .. chunk_offsets[j + 1]) and component k's chunks comp_chunk_offsets[k] ...
    // comp_chunk_offsets[k + 1] - 1
    thrust::device_vector<int> chunk_offsets;        // n_chunks + 1
    thrust::device_vector<int> comp_chunk_offsets;   // n + 1
    int n_chunks = 0;
    thrust::device_vector<uint8_t> recentre;   // per component: 1 if the solve recentres it (with its group, below). LabelComponents sets 1
                                               // on every pocket (no DIRICHLET cell); a solve sets its own (SetRecentreGroups)
    // the recentring groups (S2 section 4.4, CM section 7.3's amendment): the components that a solve recentres as one unit, by
    // the mean over all their cells. group[k] is component k's group, 0 ... n_groups - 1 in the order of their lowest
    // components; group_members lists the components group by group, ascending within one, between group_offsets (n_groups
    // + 1). LabelComponents makes every component a group of its own; the components of one group share their recentre flag.
    // S7 Task 7b: group_offsets holds n + 1 entries whatever n_groups is (the groups past n_groups empty) and group_means n, so that a
    // captured recentring does not depend on the group count
    thrust::device_vector<int> group, group_members, group_offsets;
    int n_groups = 0;
    mutable thrust::device_vector<double> group_means;   // RecentrePerComponent's, per group (n slots, the first n_groups used)
    int n = 0;
    thrust::device_vector<uint8_t> open;       // per component: 1 if open (an open face to a DIRICHLET cell); the open ones are 0 ... n_open - 1
    int n_open = 0;
    // S7 A10 (the plan's Task 9): the labelling's passes on the device (they were the host's `passes`; the count is now the device's,
    // read with the step's record, StepRecord::labelling_passes, and by LabellingPasses). pass_cap: the most passes a labelling runs
    // (AirSolver copies its cap, 1,000, at each labelling; the test hook SetLabellingCap lowers it); label_graph: the passes as a WHILE
    // graph, rebuilt (by cudaGraphExecUpdate where the driver allows it, WhileGraph) whenever label_key changes: every array the graph
    // reads or writes, the leaf tiles' count (its launch widths) and the cap (a kernel argument), compared exactly (P4);
    // loop_state: [0 a key changed in this pass, 1 the passes, 2 the parity (1: the last pass wrote keys), 3 the last pass changed a key]
    // (S7 Task 10, Task 9's review M-3: the fifth word, a guard of the block replay that was never built, is gone); crosscheck:
    // AirSolver's, whose kCheckLabelling runs 83a5db6's host-checked loop from the same initial keys on check_a and check_b and compares
    // its labels and pass count with the device's (test-only, P-R11). S7 Task 10 (Task 9's review M-5): use_graph false runs 83a5db6's
    // host loop instead of the graph (the legacy profile: AirSolver::set_labelling_graph, from the coupled driver's profile), with the
    // same cap and record words; graph_ran: the last labelling launched the graph (StepInfo::labelling_graph, the ledger's graphs bit 2)
    int pass_cap = 1000;
    bool use_graph = true;
    bool graph_ran = false;
    air::WhileGraph label_graph;
    struct LabelGraphKey {
        const void *label = nullptr, *keys = nullptr, *leaves = nullptr, *links = nullptr, *state = nullptr, *record = nullptr;
        int n_leaf = 0, cap = 0;
        bool operator==(const LabelGraphKey& o) const {
            return label == o.label && keys == o.keys && leaves == o.leaves && links == o.links && state == o.state && record == o.record &&
                   n_leaf == o.n_leaf && cap == o.cap;
        }
    } label_key;
    thrust::device_vector<int> loop_state;
    air::Crosscheck* crosscheck = nullptr;
    thrust::device_vector<uint32_t> check_a, check_b;

    // the grid it labelled, as the table and the recentring read it
    const HADeviceGrid<Tile>* grid = nullptr;
    thrust::device_vector<HATileInfo<Tile>> leaf_tiles;   // per leaf serial
    thrust::device_vector<TileLinks> links;               // per leaf serial
    thrust::device_vector<int> all_to_leaf;               // per tile of grid.dAllTiles: its leaf serial, -1 for a tile that is not a leaf
    std::vector<int> level_first;                         // per level: the index in grid.dAllTiles of its first tile

    // scratch, kept to reuse its memory: the passes' second key array (the compaction's sorted keys after them); changed, the host-checked
    // loop's word (kCheckLabelling's only, since S7 A10)
    thrust::device_vector<uint32_t> keys;
    thrust::device_vector<int> slot_leaf, level_base, changed;
    mutable thrust::device_vector<double> chunk_sums, sums;   // RecentrePerComponent's, per chunk and per component
    mutable thrust::device_vector<char> reduce_temp;
    // BuildComponentTable's per wall (tile, cell, axis) and its two sides' components (S7 A3, P1: kept, were device_vectors per call)
    mutable thrust::device_vector<int3> table_walls;
    mutable thrust::device_vector<uint2> table_sides;

    // S7 A5 (the plan's Task 7): whether a component's recentre flag is set - LabelComponents: a pocket (n_open < n); SetRecentreGroups:
    // a flag given - which decides whether a solve recentres at all (GMGSolver: with components, only when one is flagged; an
    // unflagged component's subtraction returns, SubtractMeansKernel, so a solve without one leaves r as the recentring would).
    // force_any_flagged, test-only (the hook ForceRecentring): any_flagged reported true with the flags unchanged, the recentring
    // launched as 83a5db6 launched it
    bool any_flagged = false;
    bool force_any_flagged = false;
    // S7 A4 (P4): the index's generation, a new value (NextGridGeneration, HAGrid.h) at every labelling and whenever an array or a count
    // that a captured recentring holds moves or changes size (SetRecentreGroups' groups, the sums' arrays, the group means): a CG graph
    // with the recentring inside replays only at the generation it was captured at
    mutable uint64_t generation = 0;
};

// the table of the components (host): per component its cells, open flag, wall area A_W (the walls with exactly one side
// in it: CM section 5.5's G_PP) and area_internal (the walls with both sides in it), Q and mean_x being the last Robin
// solve's or commit's (src/air/robin.h; 0 after the labelling); per pair of components that share walls the sum of those
// walls' A_f (minus G_PP'); per wall of the list its two
// components. The sign of wall f for a component is s = +1 for the component of c- (the lower cell, f is its upper face)
// and -1 for the component of c+ (the owner, f its lower face), and 0 when both are the same component: the divergence's
// outward sign (CM section 3.6, s_{P,f})
struct ComponentTable {
    std::vector<air::Component> comp;
    std::vector<std::tuple<int, int, double>> shared_area;   // (P, P', sum of A_f over the walls between them), P < P', ascending
    std::vector<std::pair<int, int>> wall_components;        // per wall: the components of c- and c+
};

// labels the INTERIOR leaf cells of the grid (the leaf types and the wall bits of the step must be set, and
// CalcCellTypesFromLeafs run, as after FluidEuler::adaptAndAdvect) and compacts the labels: n, the open flags, the
// recentring flags (1 on every pocket), cell_order and seg_offsets. A grid that breaks the ghost tiles' rule (a ghost tile whose
// parent is not a leaf) or the 2:1 balance (a leaf
// tile next to a non-leaf one whose children on that side are not leaves) puts the smallest such leaf serial into the step record's
// words kErrLinkGhostParent and kErrLinkFineChild (S7 A2; record, AirSolver's device record, must be given), which the step's end
// reads and throws as std::logic_error with LinkErrorMessage; throws std::runtime_error on a CUDA error. S7 A10: the passes run on the
// device (index.label_graph), at most index.pass_cap of them; the pass count goes into record->labelling_passes and, when the cap
// stopped a labelling whose last pass still changed a key, the passes into the error word kErrLabellingCap, which the step's end
// throws as std::runtime_error "air components: the component labelling did not settle in N passes (L leaf tiles)" (section 11.2
// mode 2); the step's end also logs the Warn of more than kComponentPassesWarn passes (AirSolver::read_step_record)
void LabelComponents(HADeviceGrid<Tile>& grid, ComponentIndex& index, air::StepRecord* record);
// S7 A10: the last labelling's passes, read from the device (one synchronisation: the tests' and the crosscheck's read; the step reads
// the count with its record); 0 for a grid without leaf tiles
int LabellingPasses(const ComponentIndex& index);
// the message of a link error of the labelled grid (S7 A2; the synchronous check's text): link_error 0 for kErrLinkGhostParent, 1
// for kErrLinkFineChild, leaf_serial the record's word (an index into index.leaf_tiles, one element downloaded)
std::string LinkErrorMessage(const ComponentIndex& index, int link_error, int leaf_serial);

// the table of the labelled grid: cells and open per component, the walls' two components (c+ the cell (tile, cell) of
// the wall, tile the index in grid.dTileArrays[wall_level]; c- its lower neighbour along axis, in the same tile or the -
// neighbour tile); a wall between two different components adds A_f to the A_W of both and to their shared area, a wall
// with both cells in one component adds A_f once to its area_internal (sums in the walls' order; the shared areas after
// a stable sort of the pairs). Throws std::logic_error when a wall's cell is not an INTERIOR leaf cell of wall_level
void BuildComponentTable(const ComponentIndex& index, const std::vector<air::Wall>& walls, int wall_level, ComponentTable& table);

// subtracts from channel, on the cells of every component with recentre[k] = 1, the mean of channel over its group's cells
// (each INTERIOR cell counted once; a group of one component: the component's mean); the other cells are left as they are.
// The sums are in double and in a fixed order, so the same channel gives the same bits in every run:
// cub::DeviceSegmentedReduce over the chunks (a thread block per chunk of at most kSumChunk cells, no look-back between
// blocks), then over each component's chunk sums, then a group's components' sums and counts added in the order of its
// members (a thread per group). (A device-wide
// reduce-by-key, cub's or thrust's, combines the blocks' partial sums by a decoupled look-back whose grouping depends on
// timing: its sums differed in the last digits between identical calls; one block per component alone would take a
// component of a million cells on one block.) grid must be the grid the index labelled (std::logic_error otherwise)
void RecentrePerComponent(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index);
// S7 A4 (P4: no allocation inside a captured region): the recentring's arrays sized for the index - the sums per component and per
// chunk, the group means at their counts, and the sums' temporary storage at cub's two size queries - so that RecentrePerComponent
// allocates nothing and can be captured; a growth is noted (air::NoteGrowth) and a new size moves index.generation. LabelComponents
// calls it, and so does the CG graph before its capture
void ReserveRecentring(const ComponentIndex& index);
// the recentring of the next solves (S2 section 4.4): per component (host arrays, one per component) rep[k], the lowest
// component of k's group (rep[k] <= k and rep[rep[k]] = rep[k]), and recentre[k], equal on the components of one group.
// Throws std::logic_error otherwise. S7 A5, A4: sets any_flagged (a flag set, or force_any_flagged), and moves generation when an array
// it writes moves or changes size (the group count)
void SetRecentreGroups(ComponentIndex& index, const std::vector<int>& rep, const std::vector<uint8_t>& recentre);
// per component, the sum of channel over its INTERIOR cells (each counted once), in double and in the fixed order of
// RecentrePerComponent's sums (the same channel gives the same bits in every run); into index.sums (device) and, when
// sums is given, into sums (host, after a synchronisation). grid must be the grid the index labelled (std::logic_error
// otherwise). The Robin solve's and the commit's means of x (src/air/robin.h) are these sums over the cell counts
void ComponentChannelSums(HADeviceGrid<Tile>& grid, int channel, const ComponentIndex& index, std::vector<double>* sums = nullptr);
// per component, the outward flux (m^3/s) through its solid faces, Q_P's second term (CM section 3.6, 1_P^T D_S u_S): the
// faces with a NEUMANN side (the box's sides with their inflow velocity, the solid spheres) and the wall-bit faces whose
// slot's triangle has three known vertices (tri_solid[triangle] = 1, device; nullptr: every wall-bit face) or that have no
// slot, with the face velocities of channel u_channel (u_channel + axis) as the divergence sums them; each INTERIOR cell's
// faces in double, then RecentrePerComponent's fixed-order sums. The walls (the other wall-bit faces) are not counted:
// their flux, Q_P's first term, is summed per wall on the host (src/air/robin.h). Into flux (host, after a synchronisation);
// with abs_flux, per component also the sum of |A_f u_f| over the same faces (the commit's sealed-group check, robin.h)
void ComponentSolidFlux(const ComponentIndex& index, int u_channel, const WallBlock* blocks, const uint8_t* tri_solid, std::vector<double>& flux,
                        std::vector<double>* abs_flux = nullptr);
