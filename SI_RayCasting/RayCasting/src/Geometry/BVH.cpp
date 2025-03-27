#include "BVH.h"

#include "LightSampler.h"

namespace Geometry
{
	const double bvh::ct = 1., bvh::ci = 1.;

	bvh::bvh(std::deque<::std::pair<BoundingBox, Geometry>>& geometries, size_t max_depth, size_t min_triangles) :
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
		while (!building_stack.empty())
		{
			bvh_node* node = building_stack.top();
			building_stack.pop();

			double cost = 0;
			size_t pivot = sah(node, cost);

			// leaf test : if the partition cost is greater than no partition at all, make node a leaf
			// TODO: add previous tests ? (node->m_depth >= max_depth || node->m_end_triangle - node->m_begin_triangle <= min_triangles)
			if (cost > (node->m_end_triangle - node->m_begin_triangle) * ci)
			{
				node->m_is_leaf = true;
				node->m_bbox.update(node->m_bbox.min() - Math::Vector3f(.01f));
				node->m_bbox.update(node->m_bbox.max() + Math::Vector3f(.01f));
				continue;
			}

			//inserting right child
			m_nodes.emplace_back(node->m_begin_triangle + pivot, node->m_end_triangle, node->m_depth + 1);
			node->m_right_child = &m_nodes.back();
			building_stack.push(&m_nodes.back());
			// inserting left child
			m_nodes.emplace_back(node->m_begin_triangle, node->m_begin_triangle + pivot, node->m_depth + 1);
			node->m_left_child = &m_nodes.back();
			building_stack.push(&m_nodes.back());
		}

		// update non leaves bounding boxes
		for (auto it = m_nodes.rbegin(); it != m_nodes.rend(); ++it)
		{
			bvh_node& node = *it;
			if (!node.m_is_leaf)
			{
				// add the missing padding coming from leaves
				node.m_bbox.update(node.m_left_child->m_bbox);
				node.m_bbox.update(node.m_right_child->m_bbox);
			}
		}
	}

	size_t bvh::sah(bvh_node* node, double& cost)
	{
		double min_cost_x = std::numeric_limits<double>().max(), min_cost_y = min_cost_x, min_cost_z = min_cost_x;
		size_t k_x = this->sah_axis(node, 0, min_cost_x);
		size_t k_y = this->sah_axis(node, 1, min_cost_y);
		size_t k_z = this->sah_axis(node, 2, min_cost_z);

		if (min_cost_x <= min_cost_y && min_cost_x <= min_cost_z)
		{
			auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[0] < b->center()[0]; };
			std::sort(m_triangles.begin() + node->m_begin_triangle, m_triangles.begin() + node->m_end_triangle, sort);
			cost = min_cost_x;
			return k_x;
		}
		if (min_cost_y <= min_cost_x && min_cost_y <= min_cost_z)
		{
			auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[1] < b->center()[1]; };
			std::sort(m_triangles.begin() + node->m_begin_triangle, m_triangles.begin() + node->m_end_triangle, sort);
			cost = min_cost_y;
			return k_y;
		}
		// should already be sorted by the last call to sah_axis
		auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[2] < b->center()[2]; };
		assert(std::is_sorted(m_triangles.begin() + node->m_begin_triangle, m_triangles.begin() + node->m_end_triangle, sort));
		cost = min_cost_z;
		return k_z;
	}

	size_t bvh::sah_axis(bvh_node* node, size_t axis, double& min_cost)
	{
		auto sort = [&](const Triangle* a, const Triangle* b) { return a->center()[axis] < b->center()[axis]; };

		// sort the sub vector over the dedicated axis
		std::sort(m_triangles.begin() + node->m_begin_triangle, m_triangles.begin() + node->m_end_triangle, sort);

		// we're going to compute all bboxes by moving a pivot from left to right and another from right to left
		const size_t nbT = node->m_end_triangle - node->m_begin_triangle;
		std::vector<BoundingBox> bboxes_left(nbT-1, BoundingBox());
		std::vector<BoundingBox> bboxes_right(nbT-1, BoundingBox());

		// compute all bounding boxes
		bboxes_left[0].update(*m_triangles[node->m_begin_triangle]);
		bboxes_right[bboxes_right.size()-1].update(*m_triangles[node->m_end_triangle - 1]);
		for (size_t k = 1 ; k < bboxes_left.size() ; ++k)
		{
			bboxes_left[k].update(bboxes_left[k - 1]);
			bboxes_left[k].update(*m_triangles[node->m_begin_triangle + k]);

			bboxes_right[bboxes_right.size() - 1 - k].update(bboxes_right[bboxes_right.size() - k]);
			bboxes_right[bboxes_right.size() - 1 - k].update(*m_triangles[node->m_end_triangle - 1 - k]);
		}

		// compute to current node's bounding box (/!\ won't include padding, must add it back later)
		node->m_bbox = BoundingBox(bboxes_left[0]); node->m_bbox.update(bboxes_right[0]);
		double Sb = node->m_bbox.surface();

		// then we compute the best partition
		size_t best_k = 0;
		for (size_t k = 0 ; k < bboxes_left.size() ; ++k)
		{
			double cost = ct + bboxes_left[k].surface() / Sb * (k + 1) * ci + bboxes_right[k].surface() / Sb * (nbT - 1 - k) * ci;
			if (cost < min_cost)
			{
				min_cost = cost;
				best_k = k;
			}
		}

		return best_k;
	}

	RayTriangleIntersection bvh::get_intersection(const Ray& ray) const
	{
		double entryT = 0., exitT = 0.;
		bool inter = m_root->m_bbox.intersect(ray, 0., std::numeric_limits<double>().max(), entryT, exitT);

		if (!inter) return {};

		return this->get_intersection_rec(ray, m_root, entryT, exitT);
	}

	RayTriangleIntersection bvh::get_intersection_rec(const Ray& ray, bvh_node* node, double entryT, double exitT) const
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

	RayTriangleIntersection bvh::get_intersection_both(const Ray& ray, bvh_node* A_idx, double entryA, double exitA, bvh_node* B_idx, double entryB, double exitB) const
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

	void bvh::display_bvh() const
	{
		size_t i = 0;
		for (const bvh_node& node : m_nodes)
		{
			std::cout << "node " << i << "\n";

			if (node.m_is_leaf)
			{
				std::cout << "leaf, nb triangle: " << node.m_end_triangle - node.m_begin_triangle << ", from " << node.m_begin_triangle << " to " << node.m_end_triangle << "\n";
				for (auto it = m_triangles.begin() + node.m_begin_triangle; it != m_triangles.begin() + node.m_end_triangle; ++it)
				{
					std::cout << "=> " << (*it)->center()[0] << std::endl;
				}
			}
			else
			{
				std::cout << "node, left: " << node.m_left_child << ", right: " << node.m_right_child << "\n";
			}
			std::cout << "\n";
			++i;
		}
		std::cout << std::endl;
	}

}

