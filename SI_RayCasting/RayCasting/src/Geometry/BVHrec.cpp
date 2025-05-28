#include "BVHrec.h"

namespace Geometry
{
	bvh_rec::bvh_rec(const ::std::deque<::std::pair<BoundingBox, Geometry> >& geometries, int max_depth, int min_triangles)
		: left_(nullptr), right_(nullptr), depth_(0), max_depth_(max_depth), min_triangles_(min_triangles)
	{
		// insert all triangles from all geometries into the BVH deque
		for (const auto& geometry_pair : geometries) {
			for (const Triangle& triangle : geometry_pair.second.getTriangles()) {
				triangles_.push_back(&triangle);
			}
		}
		make_bvh();
	}

	bvh_rec::bvh_rec(const std::deque<const Triangle*>& triangles, unsigned int depth, unsigned int max_depth, unsigned int min_triangles)
		: triangles_(triangles), left_(nullptr), right_(nullptr), depth_(depth), max_depth_(max_depth), min_triangles_(min_triangles)
	{
		make_bvh();
	}

	void bvh_rec::make_bvh()
	{
		// recursion stop test
		is_leaf_ = triangles_.size() <= min_triangles_ || depth_ >= max_depth_;
		if (is_leaf_) {
			// a leaf must construct its bounding box using its triangles
			for (const Triangle* triangle : triangles_) {
				bounding_box_.update(*triangle);
			}
			bounding_box_.update(bounding_box_.min() - Math::Vector3f(.01f));
			bounding_box_.update(bounding_box_.max() + Math::Vector3f(.01f));
			return;
		}

		// alternate between x/y/z-axis sort
		auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[depth_ % 3] < b->center()[depth_ % 3]; };
		//auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[0] < b->center()[0]; };
		std::sort(triangles_.begin(), triangles_.end(), sort);

		// split the bvh_rec node in half using the median
		const int mid_point = (int)(triangles_.size() / 2);
		left_ = new bvh_rec({ triangles_.begin(), triangles_.begin() + mid_point }, depth_ + 1, max_depth_, min_triangles_);
		right_ = new bvh_rec({ triangles_.begin() + mid_point, triangles_.end() }, depth_ + 1, max_depth_, min_triangles_);

		// construct the node bounding box as the union of its child bounding boxes
		bounding_box_.update(left_->bounding_box_);
		bounding_box_.update(right_->bounding_box_);
	}

	bvh_rec::~bvh_rec()
	{
		if (left_ != nullptr) {
			delete left_;
			left_ = nullptr;
		}
		if (right_) {
			delete right_;
			right_ = nullptr;
		}
	}

	RayTriangleIntersection bvh_rec::get_intersection(const Ray& ray) const
	{
		double entryT = 0., exitT = 0.;
		bool inter = bounding_box_.intersect(ray, 0., std::numeric_limits<double>().max(), entryT, exitT);

		if (!inter) return {};

		return this->get_intersection_rec(ray, entryT, exitT);
	}

	RayTriangleIntersection bvh_rec::get_intersection_both(const Ray& ray, bvh_rec* A, double entryA, double exitA, bvh_rec* B, double entryB, double exitB)
	{
		RayTriangleIntersection interA = A->get_intersection_rec(ray, entryA, exitA);

		if (!interA.valid()) return B->get_intersection_rec(ray, entryB, exitB);

		if (interA.tRayValue() > entryB) {
			// +0.01: patch to allow finding points at the limit of the bounding boxes
			RayTriangleIntersection interB = B->get_intersection_rec(ray, entryB, interA.tRayValue() + 0.01f);
			return (interB.valid() && interB.tRayValue() < interA.tRayValue()) ? interB : interA;
		}

		return interA;
	}

	RayTriangleIntersection bvh_rec::get_intersection_rec(const Ray& ray, double entryT, double exitT) const
	{
		// Teacher's algorithm
		if (is_leaf_) {
			CastedRay casted_ray(ray);
			for (const Triangle* triangle : triangles_) {
				casted_ray.intersect(triangle);
			}
			return casted_ray.intersectionFound();
		}

		double entryL = 0., exitL = 0., entryR = 0., exitR = 0.;
		bool interL = left_->bounding_box_.intersect(ray, entryT, exitT, entryL, exitL);
		bool interR = right_->bounding_box_.intersect(ray, entryT, exitT, entryR, exitR);

		if (interL && interR) {
			if (entryL < entryR) return get_intersection_both(ray, left_, entryL, exitL, right_, entryR, exitR);
			return get_intersection_both(ray, right_, entryR, exitR, left_, entryL, exitL);
		}

		if (interL) return left_->get_intersection_rec(ray, entryL, exitL);
		if (interR) return right_->get_intersection_rec(ray, entryR, exitR);

		return {};
	}
}