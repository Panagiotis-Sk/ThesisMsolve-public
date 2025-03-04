//TODO: A thread safe Table3D is needed with an atomic method: 
//      GetOrAddNew(int orderXi, int orderEta, int orderZeta Func<int, int, int, TriangularPrism3D> createFunc). This quadrature  
//      class should also be thread safe. What about distributed systems?
namespace MGroup.MSolve.Numerics.Integration.Quadratures
{
	using System;
	using System.Collections.Generic;

	using MGroup.MSolve.DataStructures;

	/// <summary>
	/// Contains the 3D Gauss-Legendre integration rules of varying orders. These are created as tensor products of 
	/// <see cref="GaussLegendre1D"/> rules along each axis. Each quadrature is a singleton that can be accessed through this 
	/// class.
	/// Authors: Dimitris Tsapetis, Serafeim Bakalakos
	/// </summary>
	public sealed class TriangularPrism3D : IQuadrature3D
	{
		private const int initialCapacity = 10;

		private static readonly Table<int, int, TriangularPrism3D> quadratures =
			new Table<int, int, TriangularPrism3D>(initialCapacity);

		public static TriangularPrism3D GetQuadratureWithOrder(int inPlaneOrder, int orderZeta)
		{
			//TODO: these should be thread safe and atomic.
			bool exists = quadratures.TryGetValue(inPlaneOrder, orderZeta, out TriangularPrism3D quadrature);
			if (!exists)
			{
				quadrature = new TriangularPrism3D(inPlaneOrder, orderZeta);
				quadratures[inPlaneOrder, orderZeta] = quadrature;
			}

			return quadrature;
		}

		private TriangularPrism3D(int inplaneOrder, int orderZeta)
		{
			TriangleQuadratureSymmetricGaussian quadratureInPlane;

			switch (inplaneOrder)
			{
				case 1:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order1Point1;
					break;
				case 2:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order2Points3;
					break;
				case 3:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order3Points4;
					break;
				case 4:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order4Points6;
					break;
				case 5:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order5Points7;
					break;
				case 6:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order6Points12;
					break;
				case 7:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order7Points13;
					break;
				case 8:
					quadratureInPlane = TriangleQuadratureSymmetricGaussian.Order8Points16;
					break;
				default:
					throw new ArgumentException("Invalid inplaneOrder value. Supported values are 1 to 8.");
			}

			GaussLegendre1D quadratureZeta = GaussLegendre1D.GetQuadratureWithOrder(orderZeta);
			var points3D = new List<GaussPoint>();

			// Combine the integration rules of each axis. The order is Xi minor - Eta middle - Zeta major
			// WARNING: Do not change their order. Other classes, such as the ones that implement extrapolations, depend on it.
			foreach (var pointZeta in quadratureZeta.IntegrationPoints)
			{
				foreach (var planePoint in quadratureInPlane.IntegrationPoints)
				{
					points3D.Add(new GaussPoint(planePoint.Xi, planePoint.Eta, pointZeta.Xi,
							 planePoint.Weight * pointZeta.Weight));
					
				}
			}

			this.IntegrationPoints = points3D;
		}

		/// <summary>
		/// The integration points are sorted based on an order strictly defined for each quadrature.
		/// </summary>
		public IReadOnlyList<GaussPoint> IntegrationPoints { get; }
	}
}
