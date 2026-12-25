#pragma once

#include "GMGSolver.h"
#include "boundaries.h"//aero_solver: the box scene's solids and its open-side rule (src/air/boundaries.h; src/cirrus/IMPORT.md)


#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// aero_solver: the smoke sphere (the oracle) and the JSON box scene; upstream's other 15 cases are deleted (src/cirrus/IMPORT.md)
enum TestCase { SMOKESPHERE, BOX };

class FluidParams {
public:
	//parameters read from json
	TestCase mTestCase;
	// "test": "box" (JSON-described scene, src/cirrus/IMPORT.md)
	static constexpr int kBoxMaxSpheres = 8, kBoxMaxRefineBoxes = 8;
	int mBoxTiles[3] = {1, 1, 1};
	uint8_t mBoxBoundaryType[6] = {NEUMANN, NEUMANN, NEUMANN, NEUMANN, NEUMANN, NEUMANN};   // x-,x+,y-,y+,z-,z+
	Vec mBoxInflow = Vec(0, 0, 0);
	int mBoxNumSpheres = 0;      Vec mBoxSphereCenter[kBoxMaxSpheres];  T mBoxSphereRadius[kBoxMaxSpheres];
	int mBoxNumRefineSpheres = 0; Vec mBoxRefineCenter[kBoxMaxSpheres]; T mBoxRefineRadius[kBoxMaxSpheres];
	int mBoxNumRefineBoxes = 0;  Vec mBoxRefineMin[kBoxMaxRefineBoxes]; Vec mBoxRefineMax[kBoxMaxRefineBoxes];
	bool mBoxRefineInitial = false;
	//aero_solver (S2 P2, section 4.12, src/cirrus/IMPORT.md): the box scene's air density rho (kg/m^3, the Robin walls' factor), the
	//band's dilation k_b in cells of fine_level (band_cells), and the number of entries of its sheets list, which
	//air::AirSolver reads (src/air/sheets.h)
	double mRho = 1.2;
	int mBandCells = 2;
	int mBoxNumSheets = 0;
	//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): the box scene's solids (src/air/boundaries.h: a box, a cylinder or a
	//sphere whose faces carry a prescribed velocity; a cylinder with an outlet and an intake is a dryer)
	int mBoxNumSolids = 0;
	BoxSolid mBoxSolids[kBoxMaxSolids];
	//aero_solver (S2 P13, section 4.12, src/cirrus/IMPORT.md): the box scene's particle and run settings. particles_per_cell: the
	//particles the reseeding puts into an empty cell (upstream's constant FluidEuler::mNumParticlesPerCell = 8; also SMOKESPHERE's).
	//seed: the regions the reseeding fills, the union of the sheet's band (the band's tiles, PoissonTile::mIsBand), the dryers'
	//nozzle volumes and up to kBoxMaxSeedBoxes boxes, which start at fine_level; without it, the refine regions and the nozzles,
	//as before. probe_stride, dump_format and ledger: air_run's loop and air::AirSolver read them (src/air/README.md)
	static constexpr int kBoxMaxSeedBoxes = 8;
	int mParticlesPerCell = 8;
	bool mBoxHasSeed = false, mBoxSeedBand = false, mBoxSeedNozzle = false;
	int mBoxNumSeedBoxes = 0; Vec mBoxSeedMin[kBoxMaxSeedBoxes]; Vec mBoxSeedMax[kBoxMaxSeedBoxes];
	int mProbeStride = 20;
	int mDumpFormat = 1;
	bool mLedger = false;

	// true inside any refine sphere or refine box
	__hostdev__ bool boxInRefineRegion(const Vec& pos) const {
		for (int i = 0; i < mBoxNumRefineSpheres; i++)
			if ((pos - mBoxRefineCenter[i]).length() <= mBoxRefineRadius[i]) return true;
		for (int i = 0; i < mBoxNumRefineBoxes; i++) {
			bool inside = true;
			for (int a = 0; a < 3; a++) inside = inside && (mBoxRefineMin[i][a] <= pos[a] && pos[a] <= mBoxRefineMax[i][a]);
			if (inside) return true;
		}
		return false;
	}
	// true when the axis-aligned box [lo, hi] meets any refine region (sphere by its bounding box)
	__hostdev__ bool boxMeetsRefineRegion(const Vec& lo, const Vec& hi) const {
		for (int i = 0; i < mBoxNumRefineSpheres; i++) {
			bool sep = false;
			for (int a = 0; a < 3; a++) sep = sep || (hi[a] < mBoxRefineCenter[i][a] - mBoxRefineRadius[i]) || (lo[a] > mBoxRefineCenter[i][a] + mBoxRefineRadius[i]);
			if (!sep) return true;
		}
		for (int i = 0; i < mBoxNumRefineBoxes; i++) {
			bool sep = false;
			for (int a = 0; a < 3; a++) sep = sep || (hi[a] < mBoxRefineMin[i][a]) || (lo[a] > mBoxRefineMax[i][a]);
			if (!sep) return true;
		}
		return false;
	}
	//aero_solver (S2 section 4.12, src/cirrus/IMPORT.md): the point lies in a seed box; the box [lo, hi] meets one
	__hostdev__ bool boxInSeedBox(const Vec& pos) const {
		for (int i = 0; i < mBoxNumSeedBoxes; i++) {
			bool inside = true;
			for (int a = 0; a < 3; a++) inside = inside && (mBoxSeedMin[i][a] <= pos[a] && pos[a] <= mBoxSeedMax[i][a]);
			if (inside) return true;
		}
		return false;
	}
	__hostdev__ bool boxMeetsSeedBox(const Vec& lo, const Vec& hi) const {
		for (int i = 0; i < mBoxNumSeedBoxes; i++) {
			bool sep = false;
			for (int a = 0; a < 3; a++) sep = sep || (hi[a] < mBoxSeedMin[i][a]) || (lo[a] > mBoxSeedMax[i][a]);
			if (!sep) return true;
		}
		return false;
	}
	//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): the solid that holds the point p (a cell's exact centre), -1 for none
	__hostdev__ int boxSolidAt(const double p[3]) const {
		for (int k = 0; k < mBoxNumSolids; k++)
			if (mBoxSolids[k].contains(p)) return k;
		return -1;
	}
	//aero_solver (S2 section 4.6): the box [lo, hi] meets a solid dilated by d (m) or a dryer's nozzle volume: the solids' lock
	__hostdev__ bool boxLocksTile(const double lo[3], const double hi[3], double d) const {
		for (int k = 0; k < mBoxNumSolids; k++)
			if (mBoxSolids[k].meetsBox(lo, hi, d) || mBoxSolids[k].nozzleMeetsBox(lo, hi)) return true;
		return false;
	}
	//aero_solver (S2 section 4.6): the point lies in a dryer's nozzle volume, where the dryer seeds particles
	__hostdev__ bool boxInNozzle(const double p[3]) const {
		for (int k = 0; k < mBoxNumSolids; k++)
			if (mBoxSolids[k].nozzleContains(p)) return true;
		return false;
	}
	//aero_solver (S2 sections 4.5, 4.6): the box scene has an open side; a dryer; a dryer with its dye source
	bool boxHasOpenSide() const {
		for (int s = 0; s < 6; s++) if (mBoxBoundaryType[s] == DIRICHLET) return true;
		return false;
	}
	bool boxHasDryer() const {
		for (int k = 0; k < mBoxNumSolids; k++) if (mBoxSolids[k].dryer) return true;
		return false;
	}
	bool boxHasDyeSource() const {
		for (int k = 0; k < mBoxNumSolids; k++) if (mBoxSolids[k].dryer && mBoxSolids[k].dye) return true;
		return false;
	}

	int mFlowMapStride;
	int mCoarseLevel;
	int mFineLevel;
	T mRefineThreshold;
	T mParticleLife;
	int mDumpStride = 1;//AIRDUMP1 frame dump every mDumpStride frames, 0 = never (aero_solver, src/air/air_dump.h)
	T mPureSDFGenerationThreshold = 0.010;
	nanovdb::Vec3R mGravity;

	//Vec smokesphere_source = Vec(1.0, 0., 0.);
	Vec smokesphere_source = Vec(0., 0., 0.4);
	Vec smokesphere_center = Vec(0.5, 0.5, 0.3);
	//Vec smokesphere_center = Vec(0.5, 0.5, 0.7);
	T smokesphere_radius = 0.05;

	//parameters set by itself
	bool mIsPureNeumann = false;

	FluidParams() {}
	FluidParams(json& j) {

		if (!j.contains("test")) Error("missing key {}", "test");//aero_solver: no default scene (src/cirrus/IMPORT.md)
		std::string test = Json::Value<std::string>(j, "test", "");
		if (test == "smokesphere") mTestCase = SMOKESPHERE;
		else if (test == "box") mTestCase = BOX;
		else Error("unknown test case {}", test);

		if (mTestCase == SMOKESPHERE) {
			mIsPureNeumann = true;
		}

		mFlowMapStride = Json::Value<int>(j, "flowmap_stride", 5);
		mCoarseLevel = Json::Value<int>(j, "coarse_level", 0);
		mFineLevel = Json::Value<int>(j, "fine_level", 6);
		mRefineThreshold = Json::Value<T>(j, "refine_threshold", 200);
		mGravity = Vec(0, 0, 0);
		mGravity[2] = Json::Value<double>(j, "gravity", -9.8);
		mParticleLife = Json::Value<T>(j, "particle_life", FLT_MAX);
		mDumpStride = Json::Value<int>(j, "dump_stride", 1);
		if (mTestCase == BOX) {
			if (!j.contains("box")) Error("box scene: missing key {}", "box");
			// read without Json::Value, which would insert a default (FluidEuler::init has read it already)
			T iso = j.contains("sdf_isovalue") ? j.at("sdf_isovalue").get<T>() : T(0.025);
			parseBox(j.at("box"), iso);
		}
	}

	// the "box" object of a "test": "box" scene; iso is the scene's sdf_isovalue
	void parseBox(json& b, T iso) {
		static const char* allowed[] = {"domain_tiles", "boundary", "inflow_velocity", "spheres", "refine", "rho", "sheets", "band_cells", "solids",
			"particles_per_cell", "seed", "probe_stride", "dump_format", "ledger"};//aero_solver: rho, sheets, band_cells, solids, particles_per_cell, seed, probe_stride, dump_format, ledger (S2 section 4.12)
		for (auto& [key, _] : b.items()) {
			bool ok = false; for (auto a : allowed) ok |= (key == a);
			if (!ok) Error("box scene: unknown key {}", key);
		}
		for (auto key : {"domain_tiles", "boundary", "inflow_velocity"})
			if (!b.contains(key)) Error("box scene: missing key {}", key);
		auto vec3 = [](const json& v) { return Vec(v.at(0).get<T>(), v.at(1).get<T>(), v.at(2).get<T>()); };
		auto tiles = b.at("domain_tiles");
		for (int a = 0; a < 3; a++) { mBoxTiles[a] = tiles.at(a).get<int>(); if (mBoxTiles[a] < 1) Error("box scene: domain_tiles must be >= 1"); }
		static const char* sides[6] = {"x-", "x+", "y-", "y+", "z-", "z+"};
		for (int s = 0; s < 6; s++) {
			std::string kind = b.at("boundary").at(sides[s]);
			if (kind == "neumann") mBoxBoundaryType[s] = NEUMANN;
			else if (kind == "open") mBoxBoundaryType[s] = DIRICHLET;
			else Error("box scene: boundary {} must be neumann or open, got {}", sides[s], kind);
		}
		// no open side: pressure is defined up to a constant, as in the closed SMOKESPHERE box (mIsPureNeumann above)
		mIsPureNeumann = true;
		for (int s = 0; s < 6; s++) if (mBoxBoundaryType[s] != NEUMANN) mIsPureNeumann = false;
		mBoxInflow = vec3(b.at("inflow_velocity"));
		if (b.contains("spheres")) for (auto& s : b.at("spheres")) {
			if (mBoxNumSpheres == kBoxMaxSpheres) Error("box scene: at most {} spheres", kBoxMaxSpheres);
			mBoxSphereCenter[mBoxNumSpheres] = vec3(s.at("center"));
			mBoxSphereRadius[mBoxNumSpheres++] = s.at("radius").get<T>();
		}
		//aero_solver (S2 P2, section 4.12, src/cirrus/IMPORT.md): rho > 0 (default 1.2), band_cells an integer >= 2 (default 2, CM section 3.1:
		//a band of at least 2 cells), sheets a list, whose entries air::AirSolver parses and loads (src/air/sheets.h)
		if (b.contains("rho")) {
			const json& v = b.at("rho");
			if (!v.is_number() || !(v.get<double>() > 0)) Error("box scene: rho must be a number > 0, got {}", v.dump());
			mRho = v.get<double>();
		}
		if (b.contains("band_cells")) {
			const json& v = b.at("band_cells");
			if (!v.is_number_integer() || v.get<long long>() < 2 || v.get<long long>() > 64) Error("box scene: band_cells must be an integer from 2 to 64, got {}", v.dump());
			mBandCells = v.get<int>();
		}
		if (b.contains("sheets")) {
			if (!b.at("sheets").is_array()) Error("box scene: sheets must be a list, got {}", b.at("sheets").dump());
			mBoxNumSheets = int(b.at("sheets").size());
		}
		//aero_solver (S2 P8, section 4.12, src/cirrus/IMPORT.md): the solids, parsed strictly by src/air/boundaries.h
		if (b.contains("solids")) mBoxNumSolids = ParseBoxSolids(b.at("solids"), mBoxSolids, kBoxMaxSolids);
		//aero_solver (S2 P13, section 4.12, src/cirrus/IMPORT.md): the particle and run settings, each refused by name when out of range
		if (b.contains("particles_per_cell")) {
			const json& v = b.at("particles_per_cell");
			if (!v.is_number_integer() || v.get<long long>() < 1 || v.get<long long>() > 64) Error("box scene: particles_per_cell must be an integer from 1 to 64, got {}", v.dump());
			mParticlesPerCell = v.get<int>();
		}
		if (b.contains("probe_stride")) {
			const json& v = b.at("probe_stride");
			if (!v.is_number_integer() || v.get<long long>() < 0 || v.get<long long>() > 1000000) Error("box scene: probe_stride must be an integer from 0 (no probe) to 1000000, got {}", v.dump());
			mProbeStride = v.get<int>();
		}
		mDumpFormat = (mBoxNumSheets > 0 || mBoxNumSolids > 0) ? 2 : 1;   // AIRDUMP2 for a scene with sheets or solids (air::AirSolver's)
		if (b.contains("dump_format")) {
			const json& v = b.at("dump_format");
			if (!v.is_number_integer() || (v.get<long long>() != 1 && v.get<long long>() != 2)) Error("box scene: dump_format must be 1 (AIRDUMP1) or 2 (AIRDUMP2), got {}", v.dump());
			mDumpFormat = v.get<int>();
		}
		if (b.contains("ledger")) {
			const json& v = b.at("ledger");
			if (!v.is_boolean()) Error("box scene: ledger must be true or false, got {}", v.dump());
			mLedger = v.get<bool>();
		}
		if (b.contains("seed")) {
			if (b.contains("refine")) Error("box scene: seed replaces refine (a seed box starts at fine_level and is reseeded): give one of the two");
			const json& s = b.at("seed");
			if (!s.is_array()) Error("box scene: seed must be a list of band, nozzle and min/max boxes, got {}", s.dump());
			mBoxHasSeed = true;
			for (const json& e : s) {
				if (e.is_string()) {
					const std::string name = e.get<std::string>();
					if (name != "band" && name != "nozzle") Error("box scene: seed: unknown region {} (band, nozzle or a min/max box)", e.dump());
					bool& flag = name == "band" ? mBoxSeedBand : mBoxSeedNozzle;
					if (flag) Error("box scene: seed: {} is listed twice", e.dump());
					if (name == "nozzle" && !boxHasDryer()) Error("box scene: seed: nozzle needs a dryer among the solids (a cylinder with an outlet)");
					flag = true;
					continue;
				}
				if (!e.is_object()) Error("box scene: seed: an entry must be band, nozzle or a min/max box, got {}", e.dump());
				for (auto& [key, _] : e.items())
					if (key != "min" && key != "max") Error("box scene: seed: unknown key {} of a box", json(key).dump());
				for (auto key : {"min", "max"}) {
					if (!e.contains(key)) Error("box scene: seed: a box misses key {}", key);
					const json& v = e.at(key);
					if (!v.is_array() || v.size() != 3 || !v[0].is_number() || !v[1].is_number() || !v[2].is_number())
						Error("box scene: seed: a box's {} must be [x, y, z], got {}", key, v.dump());
				}
				if (mBoxNumSeedBoxes == kBoxMaxSeedBoxes) Error("box scene: seed: at most {} boxes", kBoxMaxSeedBoxes);
				const Vec lo = vec3(e.at("min")), hi = vec3(e.at("max"));
				for (int a = 0; a < 3; a++)
					if (!(lo[a] <= hi[a])) Error("box scene: seed: a box's min must not exceed its max, got {}", e.dump());
				mBoxSeedMin[mBoxNumSeedBoxes] = lo;
				mBoxSeedMax[mBoxNumSeedBoxes++] = hi;
			}
		}
		if (b.contains("refine")) {
			auto& r = b.at("refine");
			for (auto& [key, _] : r.items())
				if (key != "spheres" && key != "boxes" && key != "initial") Error("box scene: unknown key refine.{}", key);
			if (r.contains("spheres")) for (auto& s : r.at("spheres")) {
				if (mBoxNumRefineSpheres == kBoxMaxSpheres) Error("box scene: at most {} refine spheres", kBoxMaxSpheres);
				mBoxRefineCenter[mBoxNumRefineSpheres] = vec3(s.at("center"));
				mBoxRefineRadius[mBoxNumRefineSpheres++] = s.at("radius").get<T>();
			}
			if (r.contains("boxes")) for (auto& bx : r.at("boxes")) {
				if (mBoxNumRefineBoxes == kBoxMaxRefineBoxes) Error("box scene: at most {} refine boxes", kBoxMaxRefineBoxes);
				mBoxRefineMin[mBoxNumRefineBoxes] = vec3(bx.at("min"));
				mBoxRefineMax[mBoxNumRefineBoxes++] = vec3(bx.at("max"));
			}
			if (r.contains("initial")) mBoxRefineInitial = r.at("initial").get<bool>();
		} else if (!mBoxHasSeed) {//aero_solver: with seed, the spheres seed nothing (S2 section 4.12, src/cirrus/IMPORT.md)
			// default: the obstacles grown by sdf_isovalue, as SMOKESPHERE grows its sphere by mPureSDFGenerationThreshold
			for (int i = 0; i < mBoxNumSpheres; i++) { mBoxRefineCenter[i] = mBoxSphereCenter[i]; mBoxRefineRadius[i] = mBoxSphereRadius[i] + iso; }
			mBoxNumRefineSpheres = mBoxNumSpheres;
		}
	}

	__device__ static bool queryBoundaryDirection1(const HATileAccessor<Tile>& acc, const int level, const Coord& g_ijk, int& boundary_axis, int& boundary_off) {
		boundary_axis = -1;
		boundary_off = 0;

		for (int axis : {0, 1, 2}) {
			for (int off : {-1, 1}) {
				auto ng_ijk = g_ijk; ng_ijk[axis] += off;
				HATileInfo<Tile> ninfo; Coord nl_ijk;
				acc.findVoxel(level, ng_ijk, ninfo, nl_ijk);
				if (ninfo.empty()) {
					boundary_axis = axis;
					boundary_off = off;
					return true;
				}

			}
		}
		return false;
	}

	__device__ static bool queryEffectiveBoundaryDirection1(const HATileAccessor<Tile>& acc, int chk_level, const HATileInfo<Tile>& info, const nanovdb::Coord& l_ijk, int& boundary_axis, int& boundary_off) {
		chk_level = min(chk_level, info.mLevel);
		int level_diff = info.mLevel - chk_level;
		
		auto g_ijk = acc.localToGlobalCoord(info, l_ijk);
		

		g_ijk = Coord(g_ijk[0] >> level_diff, g_ijk[1] >> level_diff, g_ijk[2] >> level_diff);

		//printf("level %d chk level %d diff %d g_ijk %d %d %d\n", info.mLevel, chk_level, level_diff, g_ijk[0], g_ijk[1], g_ijk[2]);
		return queryBoundaryDirection1(acc, chk_level, g_ijk, boundary_axis, boundary_off);
	}

	__hostdev__ int initialLevelTarget(const HATileAccessor<Tile>& acc, HATileInfo<Tile>& info) const {
		if (mTestCase == BOX) {
			if (mBoxRefineInitial) {
				auto world_box = acc.tileBBox(info);
				if (boxMeetsRefineRegion(world_box.min(), world_box.max())) return mFineLevel;
			}
			//aero_solver (S2 section 4.12, src/cirrus/IMPORT.md): a seed box starts at fine_level: the reseeding fills cells of fine_level
			//tiles only (the fine-level sort drops a particle in a coarser tile), and the box's particles keep its tiles fine
			if (mBoxNumSeedBoxes > 0) {
				auto world_box = acc.tileBBox(info);
				if (boxMeetsSeedBox(world_box.min(), world_box.max())) return mFineLevel;
			}
			//aero_solver (S2 sections 4.5, 4.6, src/cirrus/IMPORT.md): the solids' lock from the start: a tile meeting a solid dilated by
			//band_cells cells of fine_level, or a dryer's nozzle volume, is at fine_level in the initial grid, as at every step
			if (mBoxNumSolids > 0) {
				const double tile_size = 8.0 * double(acc.mH0) / double(1 << info.mLevel);
				double lo[3], hi[3];
				for (int a = 0; a < 3; a++) lo[a] = double(info.mTileCoord[a]) * tile_size, hi[a] = lo[a] + tile_size;
				if (boxLocksTile(lo, hi, double(mBandCells) * double(acc.mH0) / double(1 << mFineLevel))) return mFineLevel;
			}
			return mCoarseLevel;
		}
		else {
			return mCoarseLevel;
		}
	}

	__hostdev__ bool isInParticleGenerationRegion(const T current_time, const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l_ijk)const {
		if (mTestCase == SMOKESPHERE) {
			auto pos = acc.cellCenter(info, l_ijk);
			T gen_radius = smokesphere_radius + mPureSDFGenerationThreshold;
			if ((pos - smokesphere_center).length() <= gen_radius) {
				return true;
			}
			return false;
		}
		else if (mTestCase == BOX) {
			auto pos = acc.cellCenter(info, l_ijk);
			//aero_solver (S2 section 4.12, src/cirrus/IMPORT.md): with the seed key, the union of its regions: the band (the tile's band
			//flag, which the band's marking set in the adaptation that built this grid: on last, the band at the previous step's x),
			//the seed boxes and the dryers' nozzle volumes
			if (mBoxHasSeed) {
				if (mBoxSeedBand && info.tile().mIsBand) return true;
				if (boxInSeedBox(pos)) return true;
				if (mBoxSeedNozzle) {
					double p[3];
					ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l_ijk), p);
					return boxInNozzle(p);
				}
				return false;
			}
			if (boxInRefineRegion(pos)) return true;
			//aero_solver (S2 section 4.6, src/cirrus/IMPORT.md): without the seed key, a dryer seeds particles in its nozzle volume
			if (mBoxNumSolids > 0) {
				double p[3];
				ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l_ijk), p);
				return boxInNozzle(p);
			}
			return false;
		}
		return false;
	}

	__device__ uint8_t cellType(const T current_time, const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const nanovdb::Coord& l_ijk, int& boundary_axis, int& boundary_off) const;

	__device__ void setBoundaryCondition(const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const nanovdb::Coord& l_ijk, const double current_time) const {
		auto& tile = info.tile();

		if (mTestCase == SMOKESPHERE) {
			//auto source_vel = smokesphere_source;
			//auto inflow_vel_func = [=]__device__(const Vec & pos, const int axis, const int sgn) {
			//	return Vec(0, 0, source_vel);
			//	//if ((pos - Vec(0.5, 0.5, 0)).length() <= smokesphere_radius) {
			//	//	return Vec(0, 0,source_vel);
			//	//}
			//	//else {
			//	//	return Vec(0, 0, 0);
			//	//}
			//};
			//int boundary_axis, boundary_sgn;
			//if (queryBoundaryDirection(acc, info, l_ijk, boundary_axis, boundary_sgn)) {
			//	for (int axis : {0, 1, 2}) {
			//		if (axis != boundary_axis) {
			//			setSlipBoundary(acc, info, l_ijk, boundary_axis, boundary_sgn, axis);
			//		}
			//		else if (tile.type(l_ijk) == NEUMANN) {
			//			setFlowBoundary(acc, info, l_ijk, boundary_axis, boundary_sgn, inflow_vel_func, axis);
			//		}
			//	}
			//}


			//Vec vel(0, 0, -source_vel);
			//Vec vel(source_vel, 0, 0);
			//Vec omega(0, 5, 0);
			Vec vel = smokesphere_source;
			if (tile.type(l_ijk) & NEUMANN) {
				int boundary_axis, boundary_sgn;
				if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, l_ijk, boundary_axis, boundary_sgn)) {
					for (int axis : {0, 1, 2}) {
						//setFlowBoundary(acc, info, l_ijk, boundary_axis, boundary_sgn, inflow_vel_func, axis);

						//auto fpos = acc.faceCenter(axis, info, l_ijk);
						//auto r = fpos - Vec(0.5, 0.5, 0.5);
						//r[1] = 0;
						//auto vel = omega.cross(r);

						tile(Tile::u_channel + axis, l_ijk) = vel[axis];
					}
				}
			}
			else if (tile.type(l_ijk) & INTERIOR) {
				for (int axis : {0, 1, 2}) {
					auto nl_ijk = l_ijk; nl_ijk[axis] -= 1;
					int boundary_axis, boundary_sgn;
					if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, nl_ijk, boundary_axis, boundary_sgn)) {
						if (boundary_sgn == -1) {

							//auto fpos = acc.faceCenter(axis, info, l_ijk);
							//auto r = fpos - Vec(0.5, 0.5, 0.5);
							//r[1] = 0;
							//auto vel = omega.cross(r);

							tile(Tile::u_channel + axis, l_ijk) = vel[axis];
						}
					}
					//tile(Tile::u_channel + axis, l_ijk) = vel[axis];
				}
			}
		}
		else if (mTestCase == BOX) {
			Vec vel = mBoxInflow;
			if (tile.type(l_ijk) & NEUMANN) {
				int boundary_axis, boundary_sgn;
				if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, l_ijk, boundary_axis, boundary_sgn)) {
					for (int axis : {0, 1, 2}) {
						tile(Tile::u_channel + axis, l_ijk) = vel[axis];
					}
				}
				//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): a solid's cell: each of its three lower faces gets the solid's
				//velocity at tn (src/air/boundaries.h, BoxSolid::faceVelocity), the cell below being the face's other side
				else if (mBoxNumSolids > 0) {
					double p[3], q[3];
					ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l_ijk), p);
					const int k = boxSolidAt(p);
					if (k >= 0) {
						const double h = double(acc.mH0) / double(1 << info.mLevel);
						for (int axis : {0, 1, 2}) {
							for (int i = 0; i < 3; i++) q[i] = p[i];
							q[axis] -= h;
							tile(Tile::u_channel + axis, l_ijk) = T(mBoxSolids[k].faceVelocity(axis, q, mBoxSolids[k].contains(q), current_time));
						}
					}
				}
			}
			else if (tile.type(l_ijk) & INTERIOR) {
				for (int axis : {0, 1, 2}) {
					auto nl_ijk = l_ijk; nl_ijk[axis] -= 1;
					int boundary_axis, boundary_sgn;
					if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, nl_ijk, boundary_axis, boundary_sgn)) {
						if (boundary_sgn == -1 && mBoxBoundaryType[2 * boundary_axis] == NEUMANN) {
							tile(Tile::u_channel + axis, l_ijk) = vel[axis];
						}
					}
					//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): the lower face of a cell whose lower neighbour is a solid's
					//cell gets the solid's velocity at tn, this cell being the face's other side
					else if (mBoxNumSolids > 0) {
						double p[3], q[3];
						ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l_ijk), p);
						for (int i = 0; i < 3; i++) q[i] = p[i];
						q[axis] -= double(acc.mH0) / double(1 << info.mLevel);
						const int k = boxSolidAt(q);
						if (k >= 0) tile(Tile::u_channel + axis, l_ijk) = T(mBoxSolids[k].faceVelocity(axis, p, false, current_time));
					}
				}
			}
		}
	}

	//set type, velocity, smoke
	__device__ void setInitialCondition(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk)const;
};