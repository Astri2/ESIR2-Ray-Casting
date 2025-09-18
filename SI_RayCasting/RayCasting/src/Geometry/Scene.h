#ifndef _Geometry_Scene_H
#define _Geometry_Scene_H


#define BVH 1
#define TEXTURES 1
#define TEXTURES_ONLY 0

#include <windows.h>
#include <Geometry/Geometry.h>
#include <Geometry/PointLight.h>
#include <Visualizer/Visualizer.h>
#include <Geometry/Camera.h>
#include <Geometry/BoundingBox.h>
#include <Math/RandomDirection.h>
#include <windows.h>
#include <System/aligned_allocator.h>
#include <Math/Constant.h>
#include <queue>
#include <functional>
#include <random>
#include <Geometry/LightSampler.h>

#if BVH
	#include <Geometry/BVHrec.h>
	#include <Geometry/BVH.h>
#endif

namespace Geometry
{
	////////////////////////////////////////////////////////////////////////////////////////////////////
	/// \class	Scene
	///
	/// \brief	An instance of a geometric scene that can be rendered using ray casting. A set of methods
	/// 		allowing to add geometry, lights and a camera are provided. Scene rendering is achieved by
	/// 		calling the Scene::compute method.
	///
	/// \author	F. Lamarche, Université de Rennes 1
	/// \date	03/12/2013
	////////////////////////////////////////////////////////////////////////////////////////////////////
	class Scene
	{
	protected:
		/// \brief	The visualizer (rendering target).
		Visualizer::Visualizer * m_visu ;
		/// \brief	The scene geometry (basic representation without any optimization).
		::std::deque<::std::pair<BoundingBox, Geometry> > m_geometries ;
		//Geometry m_geometry ;
		/// \brief	The lights.
		std::vector<PointLight> m_lights ;
		/// \brief	The camera.
		Camera m_camera ;
		/// \brief The scene bounding box
		BoundingBox m_sceneBoundingBox;
		/// \brief number of diffuse samples for global illumination
		size_t m_diffuseSamples ;
		/// \brief Number of specular samples 
		size_t m_specularSamples ;
		/// \brief Number of light samples 
		size_t m_lightSamples;
		/// brief Rendering pass number
		int m_pass;
		/// <summary>
		/// The light sampler associated with the scene
		/// </summary>
		LightSampler m_lightSampler;

		// ######################################################################################################################################################
		// Malo's code

#if BVH
		bvh* bvh_;
#endif 

		// End of Malo's code
		// ######################################################################################################################################################

	private:
		// ######################################################################################################################################################
		// Malo's code
		RayTriangleIntersection get_intersection(const Ray& ray) const
		{
#if BVH
			return bvh_->get_intersection(ray);
#else
			// si on n'utilise pas de bvh, il faut parcourir toutes les geometries
			double min_t = 0.;
			CastedRay casted_ray(ray);
			for (const ::std::pair<BoundingBox, Geometry>& pair : this->m_geometries) {
				for (const Triangle& triangle : pair.second.getTriangles()) {
					casted_ray.intersect(&triangle);
				}
			}
			return casted_ray.intersectionFound();
#endif
		}

		RGBColor get_diffuse_color(const RayTriangleIntersection& intersection, const PointLight& light, double n_l_prod) {
			return intersection.triangle()->material()->getDiffuse() * n_l_prod * light.color();
		}

		RGBColor get_specular_color(const RayTriangleIntersection& intersection, const PointLight& light, double v_r_prod)
		{
			return intersection.triangle()->material()->getSpecular() * light.color() * std::pow(v_r_prod, intersection.triangle()->material()->getShininess());
		}

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	RGBColor Scene::sendRay(Ray const & ray, double limit, int depth, int maxDepth)
		///
		/// \brief	Sends a ray in the scene and returns the computed color
		///
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	04/12/2013
		///
		/// \param	ray			The ray.
		/// \param	depth   	The current depth.
		/// \param	maxDepth	The maximum depth.
		///
		/// \return	The computed color.
		////////////////////////////////////////////////////////////////////////////////////////////////////
	RGBColor sendRay(Ray const& ray, int depth, int maxDepth, int diffuseSamples, int specularSamples)
	{
		if (depth > maxDepth) return {};

		RayTriangleIntersection intersection = get_intersection(ray);
		if (!intersection.valid()) return depth == 0 ? RGBColor(0.,1.,1.) : RGBColor(); // skybox?

		// initialize with emissive colors
		RGBColor color = intersection.triangle()->material()->getEmissive();

		const Math::Vector3f viewer_direction = (ray.source() - intersection.intersection()).normalized();
		const Math::Vector3f normal_direction = intersection.triangle()->sampleNormal(intersection.uTriangleValue(), intersection.vTriangleValue(), ray.source()).normalized();

		for (PointLight& light : this->m_lights)
		{
			Math::Vector3f light_direction = (light.position() - intersection.intersection()).normalized();

			double n_l_prod = normal_direction * light_direction;
			// we want the light to be in positive half space of the triangle
			if (n_l_prod < 0)
			{
				continue;
			}

			const Ray shadow_ray(light.position(), -light_direction);
			RayTriangleIntersection shadow_ray_intersection = get_intersection(shadow_ray);

			// if no intersection or intersection with another triangle first, no light
			if (!shadow_ray_intersection.valid() || shadow_ray_intersection.triangle() != intersection.triangle())
			{
				continue;
			}

			// Id = Kd * ( N . Li ) * Ii
			color = color + get_diffuse_color(intersection, light, n_l_prod);

			if (intersection.triangle()->material()->getSpecular().isBlack()) continue;

			// specular
			Math::Vector3f reflected_direction = (-light_direction - normal_direction * 2.f * (-light_direction * normal_direction)).normalized();

			double v_r_prod = viewer_direction * reflected_direction;
			// we want the viewer to be in positive half space of the reflection
			if (v_r_prod < 0)
			{
				continue;
			}

			// Is = Ks * Ii * (v*r)^n
			color = color + get_specular_color(intersection, light, v_r_prod);
		}

		if (!intersection.triangle()->material()->getSpecular().isBlack())
		{
			const Math::Vector3f view_reflected_direction = (-viewer_direction - normal_direction * 2 * (-viewer_direction * normal_direction)).normalized();
			Ray ray2(intersection.intersection(), view_reflected_direction);
			RGBColor col2 = sendRay(ray2, depth + 1, maxDepth, diffuseSamples, specularSamples);
			color = color + intersection.triangle()->material()->getSpecular() * col2;
			
		}

#if TEXTURES_ONLY
		// we ignore the ligntings
		return intersection.triangle()->sampleTexture(intersection.uTriangleValue(), intersection.vTriangleValue());
#elif TEXTURES
		return color * intersection.triangle()->sampleTexture(intersection.uTriangleValue(), intersection.vTriangleValue());
#else
		// we ignore the textures
		return color;
#endif
	}
		// end of Malo's code
		// ######################################################################################################################################################
	public:

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	Scene::Scene(Visualizer::Visualizer * visu)
		///
		/// \brief	Constructor.
		///
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	03/12/2013
		///
		/// \param [in,out]	visu	If non-null, the visu.
		////////////////////////////////////////////////////////////////////////////////////////////////////
		Scene(Visualizer::Visualizer* visu)
			: m_visu(visu), m_diffuseSamples(30), m_specularSamples(30), m_lightSamples(0)
#if BVH
			, bvh_(nullptr)
#endif
		{}

		~Scene()
		{
#if BVH
			if (bvh_)
			{
				delete bvh_;
				bvh_ = nullptr;
			}
#endif
		}

		/// <summary>
		/// Prints stats about the geometry associated with the scene
		/// </summary>
		void printStats()
		{
			size_t nbTriangles = 0;
			for (auto it = m_geometries.begin(), end = m_geometries.end(); it != end; ++it)
			{
				nbTriangles += it->second.getTriangles().size();
			}
			::std::cout << "Scene: " << nbTriangles << " triangles" << ::std::endl;
		}

		/// <summary>
		/// Computes the scene bounding box.
		/// </summary>
		/// <returns></returns>
		const BoundingBox & getBoundingBox()
		{
			return m_sceneBoundingBox;
		}

		/// <summary>
		/// Sets the number of diffuse samples
		/// </summary>
		/// <param name="number"> The number of diffuse samples</param>
		void setDiffuseSamples(size_t number)
		{
			m_diffuseSamples = number;
		}

		/// <summary>
		/// Sets the number of specular samples
		/// </summary>
		/// <param name="number"></param>
		void setSpecularSamples(size_t number)
		{
			m_specularSamples = number;
		}

		/// <summary>
		/// Sets the number of light samples if the scene contains surface area lights
		/// </summary>
		/// <param name="number">The number of samples</param>
		void setLightSamples(size_t number)
		{
			m_lightSamples = number;
		}

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	void Scene::add(const Geometry & geometry)
		///
		/// \brief	Adds a geometry to the scene.
		///
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	03/12/2013
		///
		/// \param	geometry The geometry to add.
		////////////////////////////////////////////////////////////////////////////////////////////////////
		void add(const Geometry & geometry)
		{
			if (geometry.getVertices().size() == 0) { return; }
			BoundingBox box(geometry) ;
			m_geometries.push_back(::std::make_pair(box, geometry)) ;
			m_geometries.back().second.computeVertexNormals(Math::piDiv4/2);
			if (m_geometries.size() == 1)
			{
				m_sceneBoundingBox = box;
			}
			else
			{
				m_sceneBoundingBox.update(box);
			}
		}

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	void Scene::add(PointLight * light)
		///
		/// \brief	Adds a poitn light in the scene.
		///
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	04/12/2013
		///
		/// \param [in,out]	light	If non-null, the light to add.
		////////////////////////////////////////////////////////////////////////////////////////////////////
		void add(const PointLight & light)
		{
			m_lights.push_back(light) ;
		}

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	void Scene::setCamera(Camera const & cam)
		///
		/// \brief	Sets the camera.
		///
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	04/12/2013
		///
		/// \param	cam	The camera.
		////////////////////////////////////////////////////////////////////////////////////////////////////
		void setCamera(Camera const & cam)
		{
			m_camera = cam ;
		}

		////////////////////////////////////////////////////////////////////////////////////////////////////
		/// \fn	void Scene::compute(int maxDepth)
		///
		/// \brief	Computes a rendering of the current scene, viewed by the camera.
		/// 		
		/// \author	F. Lamarche, Université de Rennes 1
		/// \date	04/12/2013
		///
		/// \param	maxDepth	The maximum recursive depth.
		/// \param  subPixelDivision subpixel subdivisions to handle antialiasing
		////////////////////////////////////////////////////////////////////////////////////////////////////
		void compute(int maxDepth, int subPixelDivision = 1, int passPerPixel = 1)
		{
			// ######################################################################################################################################################
			// Malo's code

#if BVH
			
			bvh_ = new bvh(m_geometries, 16, 16);
#endif

			// end of Malo's code
			// ######################################################################################################################################################

			// We prepare the light sampler (the sampler only stores triangles with a non null emissive component).
			for (auto it = m_geometries.begin(), end = m_geometries.end(); it != end; ++it)
			{
				m_lightSampler.add(it->second);
			}

			// Step on x and y for subpixel sampling
			double step = 1.0f/subPixelDivision ;
			// Table accumulating values computed per pixel (enable rendering of each pass)
			::std::vector<::std::vector<::std::pair<int, RGBColor> > > pixelTable(m_visu->width(), ::std::vector<::std::pair<int, RGBColor> >(m_visu->width(), ::std::make_pair(0, RGBColor()))) ;

			// 1 - Rendering time
			LARGE_INTEGER frequency;        // ticks per second
			LARGE_INTEGER t1, t2;           // ticks
			double elapsedTime;
			// get ticks per second
			QueryPerformanceFrequency(&frequency);
			// start timer
			QueryPerformanceCounter(&t1);
			// Rendering pass number
			m_pass = 0;
			// Rendering

			for(int passPerPixelCounter = 0 ; passPerPixelCounter<passPerPixel ; ++passPerPixelCounter)
			{
				for (double xp = -0.5; xp < 0.5; xp += step)
				{
					for (double yp = -0.5; yp < 0.5; yp += step)
					{
						::std::cout << "Pass: " << m_pass << "/" << passPerPixel * subPixelDivision * subPixelDivision << ::std::endl;
						++m_pass;
						// Sends primary rays for each pixel (uncomment the pragma to parallelize rendering)
#pragma omp parallel for schedule(dynamic)//, 10)//guided)//dynamic)
						for (int y = 0; y < m_visu->height(); y++)
						{
							for (int x = 0; x < m_visu->width(); x++)
							{
#pragma omp critical (visu)
								m_visu->plot(x, y, RGBColor(1000.0, 0.0, 0.0));
								// Ray casting
								RGBColor result = sendRay(m_camera.getRay(((double)x + xp) / m_visu->width(), ((double)y + yp) / m_visu->height()), 0, maxDepth, m_diffuseSamples, m_specularSamples);
								// Accumulation of ray casting result in the associated pixel
								::std::pair<int, RGBColor> & currentPixel = pixelTable[x][y];
								currentPixel.first++;
								currentPixel.second = currentPixel.second + result;
								// Pixel rendering (with simple tone mapping)
#pragma omp critical (visu)
								m_visu->plot(x, y, pixelTable[x][y].second / (double)(pixelTable[x][y].first) * 10);
								// Updates the rendering context (per pixel) - warning per pixel update can be costly...
//#pragma omp critical (visu)
								//m_visu->update();
							}
							// Updates the rendering context (per line)
//#pragma omp critical (visu)
							//m_visu->update();
						}
						// Updates the rendering context (per pass)
						m_visu->update();
						// We print time for each pass
						QueryPerformanceCounter(&t2);
						elapsedTime = (double)(t2.QuadPart - t1.QuadPart) / (double)frequency.QuadPart;
						double remainingTime = (elapsedTime / m_pass)*(passPerPixel * subPixelDivision * subPixelDivision - m_pass);
						::std::cout << "time: " << elapsedTime << "s. " <<", remaining time: "<< remainingTime << "s. " <<", total time: "<< elapsedTime + remainingTime << ::std::endl;
					}
				}
			}
			// stop timer
			QueryPerformanceCounter(&t2);
			elapsedTime = (double)(t2.QuadPart - t1.QuadPart) / (double)frequency.QuadPart;
			::std::cout<<"time: "<<elapsedTime<<"s. "<<::std::endl ;
		}
	} ;
}

#endif
