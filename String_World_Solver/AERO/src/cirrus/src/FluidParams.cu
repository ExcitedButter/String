#include "FluidParams.h"

__device__ uint8_t FluidParams::cellType(const T current_time, const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const nanovdb::Coord& l_ijk, int& boundary_axis, int& boundary_off) const {
	if (mTestCase == SMOKESPHERE) {
		//z+ air
		//other walls
		bool is_neumann = false;
		bool is_dirichlet = false;

		//int boundary_axis, boundary_off;
		if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, l_ijk, boundary_axis, boundary_off)) {



			is_neumann = true;
		}

		//int boundary_axis, boundary_off;
		//if (queryBoundaryDirection(acc, info, l_ijk, boundary_axis, boundary_off)) {
		//	//if (!(boundary_axis == 2 && boundary_off > 0)) {
		//	//	is_neumann = true;
		//	//}
		//	//else {
		//	//	is_dirichlet = true;
		//	//}
		//	is_neumann = true;
		//}

		if (is_neumann) return NEUMANN;
		else if (is_dirichlet) return DIRICHLET;

		auto pos = acc.cellCenter(info, l_ijk);
		if ((pos - smokesphere_center).length() <= smokesphere_radius) {
			return NEUMANN;
		}
		return INTERIOR;
	}
	else if (mTestCase == BOX) {
		// domain sides as the JSON says; the check is at the coarse level, as the smoke sphere does
		if (queryEffectiveBoundaryDirection1(acc, mCoarseLevel, info, l_ijk, boundary_axis, boundary_off)) {
			const int side = 2 * boundary_axis + (boundary_off > 0 ? 1 : 0);   // x-,x+,y-,y+,z-,z+
			return mBoxBoundaryType[side];
		}
		auto pos = acc.cellCenter(info, l_ijk);
		for (int i = 0; i < mBoxNumSpheres; i++)
			if ((pos - mBoxSphereCenter[i]).length() <= mBoxSphereRadius[i]) return NEUMANN;
		//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): a cell whose centre (exact, in double) lies in a solid
		//(src/air/boundaries.h) is NEUMANN
		if (mBoxNumSolids > 0) {
			double p[3];
			ExactCellCentre(acc.mH0, info.mLevel, acc.localToGlobalCoord(info, l_ijk), p);
			if (boxSolidAt(p) >= 0) return NEUMANN;
		}
		return INTERIOR;
	}
	else {
		return DIRICHLET;
	}
}

__device__ void FluidParams::setInitialCondition(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) const {
	double current_time = 0.0;

	if (mTestCase == SMOKESPHERE) {
		Vec initial_vel = smokesphere_source;
		//Vec initial_vel = Vec(0, 0, smokesphere_source);
		//Vec initial_vel = Vec(0, 0, 0);

		//Vec pos = acc.cellCenter(info, l_ijk);
		//pos[2] = smokesphere_center[2];
		//if ((pos - smokesphere_center).length() <= smokesphere_radius) {
		//	initial_vel = Vec(0, 0, smokesphere_source);
		//}


		Tile& tile = info.tile();
		for (int axis : {0, 1, 2}) {
			tile(Tile::u_channel + axis, l_ijk) = initial_vel[axis];
		}
		int boundary_axis, boundary_off;
		tile.type(l_ijk) = cellType(current_time, acc, info, l_ijk, boundary_axis, boundary_off);
		tile(Tile::dye_channel, l_ijk) = 0;
	}
	else if (mTestCase == BOX) {
		Tile& tile = info.tile();
		for (int axis : {0, 1, 2}) {
			tile(Tile::u_channel + axis, l_ijk) = mBoxInflow[axis];
		}
		int boundary_axis, boundary_off;
		tile.type(l_ijk) = cellType(current_time, acc, info, l_ijk, boundary_axis, boundary_off);
		tile(Tile::dye_channel, l_ijk) = 0;
	}
}
