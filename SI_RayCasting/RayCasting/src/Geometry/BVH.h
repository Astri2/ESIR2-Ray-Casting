#pragma once

#include <vector>
#include <deque>
#include <stack>

#include "BoundingBox.h"
#include "Triangle.h"


namespace Geometry
{
	class bvh
	{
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

			bvh_node(size_t begin_triangle, size_t end_triangle, size_t depth):
				m_is_leaf(false), m_begin_triangle(begin_triangle), m_end_triangle(end_triangle), m_depth(depth), m_left_child(nullptr), m_right_child(nullptr)
			{}
		};
		std::vector<const Triangle*> m_triangles;
		std::deque<bvh_node> m_nodes;
		bvh_node* m_root;

		const size_t m_max_depth, m_min_triangles;


	public:
		bvh(std::deque<::std::pair<BoundingBox, Geometry>>& geometries, size_t max_depth, size_t min_triangles):
			m_max_depth(max_depth), m_min_triangles(min_triangles)
		{
			// pre-compute total number of triangles to allocate vector
			size_t nb_triangles = 0;
			for (const auto& geometry_pair : geometries)
			{
				nb_triangles += geometry_pair.second.getTriangles().size();
			}

			// add all the triangles to the container
			m_triangles.reserve(nb_triangles);
			for (const auto& geometry_pair : geometries)
			{
				for (const Triangle& triangle : geometry_pair.second.getTriangles())
				{
					m_triangles.push_back(&triangle);
				}
			}

			m_nodes.emplace_back(0, m_triangles.size(), 0);
			m_root = &m_nodes.front();

			std::stack<bvh_node*> building_stack;
			building_stack.emplace(m_root);
			while(!building_stack.empty())
			{
				bvh_node* node = building_stack.top();
				building_stack.pop();

				if (node->m_depth >= max_depth || node->m_end_triangle - node->m_begin_triangle <= min_triangles) {
					node->m_is_leaf = true;
					for (size_t i = node->m_begin_triangle ; i < node->m_end_triangle ; i++)
					{
						node->m_bbox.update(*m_triangles[i]);
					}
					// adding some margin to avoid float imprecision
					node->m_bbox.update(node->m_bbox.min() - Math::Vector3f(.01f));
					node->m_bbox.update(node->m_bbox.max() + Math::Vector3f(.01f));
					continue;
				}

				// sort the triangles in x/y/z-axis
				auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[(node->m_depth % 3)] < b->center()[(node->m_depth % 3)]; };
				std::sort(m_triangles.begin() + node->m_begin_triangle, m_triangles.begin() + node->m_end_triangle, sort);

				// define pivot for median cut
				// TODO: optimize this separation further
				size_t pivot = (int)((node->m_end_triangle - node->m_begin_triangle) / 2) + 1;
				//inserting right child
				m_nodes.emplace_back(node->m_begin_triangle + pivot, node->m_end_triangle, node->m_depth + 1);
				node->m_right_child = &m_nodes.back();
				building_stack.push(&m_nodes.back());
				// inserting left child
				m_nodes.emplace_back(node->m_begin_triangle, node->m_begin_triangle + pivot, node->m_depth+1);
				node->m_left_child = &m_nodes.back();
				building_stack.push(&m_nodes.back());
			}

			// update non leaves bounding boxes
			for (auto it = m_nodes.rbegin() ; it != m_nodes.rend() ; ++it)
			{
				bvh_node& node = *it;
				if (!node.m_is_leaf)
				{
					node.m_bbox.update(node.m_left_child->m_bbox);
					node.m_bbox.update(node.m_right_child->m_bbox);

					// adding some margin to avoid float imprecision
					// this one might be redundant because we already added margin on leaves
					node.m_bbox.update(node.m_bbox.min() - Math::Vector3f(.01f));
					node.m_bbox.update(node.m_bbox.max() + Math::Vector3f(.01f));
				}
			}
		}

		void display_bvh()
		{
			size_t i = 0;
			for (const bvh_node& node : m_nodes)
			{
				std::cout << "node " << i << "\n";

				if (node.m_is_leaf)
				{
					std::cout << "leaf, nb triangle: " << node.m_end_triangle - node.m_begin_triangle << ", from " << node.m_begin_triangle << " to " << node.m_end_triangle << "\n";
					for (auto it = m_triangles.begin() + node.m_begin_triangle ; it != m_triangles.begin() + node.m_end_triangle ; ++it)
					{
						std::cout << "=> " << (*it)->center()[0] << std::endl;
					}
				} else
				{
					std::cout << "node, left: " << node.m_left_child << ", right: " << node.m_right_child << "\n";
				}
				std::cout << "\n";
				++i;
			}
			std::cout << std::endl;
		}

		RayTriangleIntersection get_intersection(const Ray& ray) const
		{
			double entryT = 0., exitT = 0.;
			bool inter = m_root->m_bbox.intersect(ray, 0., std::numeric_limits<double>().max(), entryT, exitT);

			if (!inter) return {};

			return this->get_intersection_rec(ray, m_root, entryT, exitT);
		}

		RayTriangleIntersection get_intersection_rec(const Ray& ray, bvh_node* node, double entryT, double exitT) const
		{
			if (node->m_is_leaf) {
				CastedRay casted_ray(ray);
				for (auto it = m_triangles.begin() + node->m_begin_triangle; it != m_triangles.begin() + node->m_end_triangle; ++it) {
					casted_ray.intersect(*it);
				}
				return casted_ray.intersectionFound();
			}

			double entryL = 0., exitL = 0., entryR = 0., exitR = 0.;
			bool interL = node->m_left_child->m_bbox.intersect(ray, entryT, exitT, entryL, exitL);
			bool interR = node->m_right_child->m_bbox.intersect(ray, entryT, exitT, entryR, exitR);

			if (interL && interR) {
				if (entryL < entryR) return get_intersection_both(ray, node->m_left_child, entryL, exitL, node->m_right_child, entryR, exitR);
				return get_intersection_both(ray, node->m_right_child, entryR, exitR, node->m_left_child, entryL, exitL);
			}

			if (interL) return get_intersection_rec(ray, node->m_left_child, entryL, exitL);
			if (interR) return get_intersection_rec(ray, node->m_right_child, entryR, exitR);

			return {};
		}

		RayTriangleIntersection get_intersection_both(const Ray& ray, bvh_node* A_idx, double entryA, double exitA, bvh_node* B_idx, double entryB, double exitB) const
		{
			RayTriangleIntersection interA = get_intersection_rec(ray, A_idx, entryA, exitA);

			if (!interA.valid()) return get_intersection_rec(ray, B_idx, entryB, exitB);

			if (interA.tRayValue() > entryB) {
				// +0.01: patch to allow finding points at the limit of the bounding boxes
				RayTriangleIntersection interB = get_intersection_rec(ray, B_idx, entryB, interA.tRayValue() + 0.01f);
				return (interB.valid() && interB.tRayValue() < interA.tRayValue()) ? interB : interA;
			}

			return interA;
		}
	};
}
