#pragma once
#include "Triangle.h"
#include <deque>

#include "BoundingBox.h"

namespace Geometry
{
	// this class is unused, I switched to a non recursive version : bvh
	class bvh_rec final
	{
		std::deque<const Triangle*> triangles_;
		BoundingBox bounding_box_;
		bvh_rec *left_, *right_;
		bool is_leaf_;
		unsigned int depth_, max_depth_, min_triangles_;

		// construct every bvh_rec node that isn't root
		bvh_rec(const std::deque<const Triangle*>& triangles, unsigned int depth, unsigned int max_depth, unsigned int min_triangles);

		void make_bvh();

	public:
		// constructs the root of a BVH
		bvh_rec(const ::std::deque<::std::pair<BoundingBox, Geometry> >& geometries, int max_depth, int min_triangles);

		~bvh_rec();


		// intersection logic
		RayTriangleIntersection get_intersection(const Ray& ray) const;
	private:
		static RayTriangleIntersection get_intersection_both(const Ray& ray, bvh_rec* A, double entryA, double exitA, bvh_rec* B, double entryB, double exitB);

		RayTriangleIntersection get_intersection_rec(const Ray& ray, double entryT, double exitT) const;
	};
}

