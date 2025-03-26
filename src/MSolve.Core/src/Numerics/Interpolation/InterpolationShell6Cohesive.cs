namespace MGroup.MSolve.Numerics.Interpolation
{
	using System;
	using System.Collections.Generic;
	using MGroup.MSolve.Numerics.Interpolation.Inverse;
	using MGroup.LinearAlgebra.Matrices;
	using MGroup.MSolve.Numerics.Integration.Quadratures;
	using MGroup.MSolve.Discretization.Entities;
	using MGroup.MSolve.Geometry.Coordinates;
	using MGroup.MSolve.Discretization;
	using System.Collections.Concurrent;

	public class InterpolationShell6Cohesive : IsoparametricInterpolation2DBase
	{
		private static readonly InterpolationShell6Cohesive uniqueInstance = new InterpolationShell6Cohesive();

		private readonly ConcurrentDictionary<IQuadrature2D, IReadOnlyList<Matrix>> cachedN3AtGPs;

		private InterpolationShell6Cohesive() : base(CellType.Tri6, 6)
		{
			cachedN3AtGPs = new ConcurrentDictionary<IQuadrature2D, IReadOnlyList<Matrix>>();
			NodalNaturalCoordinates = new NaturalPoint[]
			{
				//TODO: validate this
				new NaturalPoint(-1.0, -1.0 / Math.Sqrt(3)),    // Node 1
				new NaturalPoint( 1.0, -1.0 / Math.Sqrt(3)),    // Node 2
				new NaturalPoint( 0.0,  2.0 / Math.Sqrt(3)),    // Node 3
				new NaturalPoint( 0.0, -1.0 / Math.Sqrt(3)),    // Midpoint 1–2 (Node 4)
				new NaturalPoint( 0.5,  0.5 / Math.Sqrt(3)),    // Midpoint 2–3 (Node 5)
				new NaturalPoint(-0.5,  0.5 / Math.Sqrt(3))     // Midpoint 3–1 (Node 6)

			};
		}

		public override IReadOnlyList<NaturalPoint> NodalNaturalCoordinates { get; }

		public static InterpolationShell6Cohesive UniqueInstance => uniqueInstance;

		/// <summary>
		/// See <see cref="IIsoparametricInterpolation2D.CheckElementNodes(IReadOnlyList{INode})"/>
		/// </summary>
		public override void CheckElementNodes(IReadOnlyList<INode> nodes)
		{
			if (nodes.Count != 6) throw new ArgumentException(
				$"A Shell6 finite element has 6 nodes, but {nodes.Count} nodes were provided.");
			// TODO: Also check the order of the nodes too and perhaps even the shape
		}

		public override IInverseInterpolation2D CreateInverseMappingFor(IReadOnlyList<INode> nodes)
			=> throw new NotImplementedException();

		protected override double[] EvaluateAt(double ksi, double heta)
		{
			double zeta = 1.0 - ksi - heta;
			double[] N1gp = new double[6]; //6=nShapeFunctions;

			N1gp[0] = zeta * (2.0 * zeta - 1.0);     // Node 1
			N1gp[1] = ksi * (2.0 * ksi - 1.0);         // Node 2
			N1gp[2] = heta * (2.0 * heta - 1.0);       // Node 3
			N1gp[3] = 4.0 * ksi * zeta;               // Node 4 (1–2)
			N1gp[4] = 4.0 * ksi * heta;                // Node 5 (2–3)
			N1gp[5] = 4.0 * heta * zeta;              // Node 6 (3–1)

			return N1gp;
		}

		protected override Matrix EvaluateGradientsAt(double ksi, double heta)
		{
			var shapeFunctionDerivativesGp = Matrix.CreateZero(2, 6); //notation per each dimension 2(0:denotes derivative ksi 1:denotes derivative heta) 6(number of shape functions and hence nodes)

			double zeta = 1.0 - ksi - heta;

			// ∂N/∂ksi
			shapeFunctionDerivativesGp[0, 0] = -4.0 * zeta + 1.0;         // ∂N1/∂ksi
			shapeFunctionDerivativesGp[0, 1] = 4.0 * ksi - 1.0;           // ∂N2/∂ksi
			shapeFunctionDerivativesGp[0, 2] = 0.0;                       // ∂N3/∂ksi
			shapeFunctionDerivativesGp[0, 3] = 4.0 * (zeta - ksi);        // ∂N4/∂ksi
			shapeFunctionDerivativesGp[0, 4] = 4.0 * heta;                // ∂N5/∂ksi
			shapeFunctionDerivativesGp[0, 5] = -4.0 * heta;               // ∂N6/∂ksi

			// ∂N/∂heta
			shapeFunctionDerivativesGp[1, 0] = -4.0 * zeta + 1.0;         // ∂N1/∂heta
			shapeFunctionDerivativesGp[1, 1] = 0.0;                       // ∂N2/∂heta
			shapeFunctionDerivativesGp[1, 2] = 4.0 * heta - 1.0;          // ∂N3/∂heta
			shapeFunctionDerivativesGp[1, 3] = -4.0 * ksi;                // ∂N4/∂heta
			shapeFunctionDerivativesGp[1, 4] = 4.0 * ksi;                 // ∂N5/∂heta
			shapeFunctionDerivativesGp[1, 5] = 4.0 * (zeta - heta);       // ∂N6/∂heta

			return shapeFunctionDerivativesGp;
		}

		public IReadOnlyList<Matrix> EvaluateN3ShapeFunctionsReorganized(IQuadrature2D quadrature)
		{
			bool isCached = cachedN3AtGPs.TryGetValue(quadrature,
				out IReadOnlyList<Matrix> N3AtGPs);
			if (isCached) return N3AtGPs;
			else
			{
				IReadOnlyList<double[]> N1 = EvaluateFunctionsAtGaussPoints(quadrature);
				N3AtGPs = GetN3ShapeFunctionsReorganized(quadrature, N1);
				cachedN3AtGPs.TryAdd(quadrature, N3AtGPs);
				return N3AtGPs;
			}
		}

		private IReadOnlyList<Matrix> GetN3ShapeFunctionsReorganized(IQuadrature2D quadrature, IReadOnlyList<double[]> N1)
		{
			//TODO reorganize cohesive shell  to use only N1 (not reorganised)

			int nGaussPoints = quadrature.IntegrationPoints.Count;
			var N3 = new Matrix[nGaussPoints]; // shapeFunctionsgpData
			for (int npoint = 0; npoint < nGaussPoints; npoint++)
			{
				double ksi = quadrature.IntegrationPoints[npoint].Xi;
				double heta = quadrature.IntegrationPoints[npoint].Eta;
				var N3gp = Matrix.CreateZero(3, 18); //6 nodes × 3 DOFs = 18

				for (int l = 0; l < 3; l++) // loop over x, y, z
				{
					for (int m = 0; m < 6; m++) // loop over shape functions
					{
						N3gp[l, l + 3 * m] = N1[npoint][m];
					}
				}

				N3[npoint] = N3gp;
			}

			return N3;
		}
	}
}
