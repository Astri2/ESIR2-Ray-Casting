#pragma once

#include <vector>
#include <deque>
#include <stack>

#include "BoundingBox.h"
#include "Triangle.h"

namespace Geometry
{
	// non recursive version of bvhrec
	class bvh
	{
		// sah constants
		static const double ct, ci;

		struct bvh_node
		{
			BoundingBox m_bbox;
			bool m_is_leaf;
			size_t m_depth;

			// for leaves, always correct
			// interval is [begin, end)
			size_t m_begin_triangle, m_end_triangle;
			// for non leaves, nullptr if leaf
			bvh_node *m_left_child, *m_right_child;

			bvh_node(size_t begin_triangle, size_t end_triangle, size_t depth, const BoundingBox& bbox):
				m_bbox(bbox), m_is_leaf(false), m_begin_triangle(begin_triangle), m_end_triangle(end_triangle), m_depth(depth), m_left_child(nullptr), m_right_child(nullptr)
			{}
		};
		std::vector<const Triangle*> m_triangles;
		std::deque<bvh_node> m_nodes;
		bvh_node* m_root;

		const size_t m_max_depth, m_min_triangles;

	public:
		bvh(std::deque<::std::pair<BoundingBox, Geometry>>& geometries, size_t max_depth, size_t min_triangles);

		RayTriangleIntersection get_intersection(const Ray& ray) const;

	private:
		/// Computes the best sorting axis and pivot using SAH algorithm
		/// sub-array will be sorted, bb computed
		/// @param node the current node
		/// @param cost the cost of the best partition
		/// @return pivot index (absolute)
		size_t sah(bvh_node* node, double& cost, BoundingBox& bbox_left, BoundingBox& bbox_right);

		// computes sah on a specific axis, used in the sah method
		size_t sah_axis(bvh_node* node, size_t axis, double& min_cost, BoundingBox& bbox_left, BoundingBox& bbox_right);

		// debug purpose method
		void display_bvh() const;

		RayTriangleIntersection get_intersection_rec(const Ray& ray, bvh_node* node, double entryT, double exitT) const;

		RayTriangleIntersection get_intersection_both(const Ray& ray, bvh_node* A_idx, double entryA, double exitA, bvh_node* B_idx, double entryB, double exitB) const;
	};
}
