#pragma once
#include "Triangle.h"
#include <deque>

#include "BoundingBox.h"

namespace Geometry
{
	class bvh final
	{
		std::deque<const Triangle*> triangles_;
		BoundingBox bounding_box_;
		bvh *left_, *right_;
		bool is_leaf_;
		unsigned int depth_, max_depth_, min_triangles_;

		// construct every bvh node that isn't root
		bvh(const std::deque<const Triangle*>& triangles, unsigned int depth, unsigned int max_depth, unsigned int min_triangles);

		void make_bvh();

	public:
		// constructs the root of a BVH
		bvh(const ::std::deque<::std::pair<BoundingBox, Geometry> >& geometries, int max_depth, int min_triangles);

		~bvh();


		// intersection logic
		RayTriangleIntersection get_intersection(const Ray& ray) const;
	private:
		static RayTriangleIntersection get_intersection_both(const Ray& ray, bvh* A, double entryA, double exitA, bvh* B, double entryB, double exitB);

		RayTriangleIntersection get_intersection_rec(const Ray& ray, double entryT, double exitT) const;
	};
}

