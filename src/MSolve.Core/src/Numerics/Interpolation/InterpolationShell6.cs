//TODO: rename IsoparametricInterpolation3DBase. It works for shells as well.
namespace MGroup.MSolve.Numerics.Interpolation
{
	using System;
	using System.Collections.Generic;
	using MGroup.MSolve.Numerics.Interpolation.Inverse;
	using MGroup.LinearAlgebra.Matrices;
	using MGroup.MSolve.Geometry.Coordinates;
	using MGroup.MSolve.Discretization.Entities;

	public class InterpolationShell6 : IsoparametricInterpolation3DBase
	{
		private static readonly InterpolationShell6 uniqueInstance = new InterpolationShell6();

		private InterpolationShell6() : base(6)
		{
			NodalNaturalCoordinates = new NaturalPoint[]
			{
				//TODO: validate this
				new NaturalPoint(-1, -1/Math.Sqrt(3), 0),   // Vertex 0
				new NaturalPoint(1, -1/Math.Sqrt(3), 0),    // Vertex 1
				new NaturalPoint(0, 2/Math.Sqrt(3), 0),     // Vertex 2
				new NaturalPoint(0, -1/Math.Sqrt(3), 0),    // Midpoint of edge 0-1
				new NaturalPoint(0.5, 0.5/Math.Sqrt(3), 0), // Midpoint of edge 1-2
				new NaturalPoint(-0.5, 0.5/Math.Sqrt(3), 0) // Midpoint of edge 2-3


			};
		}

		public override IReadOnlyList<NaturalPoint> NodalNaturalCoordinates { get; }

		public static InterpolationShell6 UniqueInstance => uniqueInstance;

		/// <summary>
		/// See <see cref="IIsoparametricInterpolation2D.CheckElementNodes(IReadOnlyList{INode})"/>
		/// </summary>
		public override void CheckElementNodes(IReadOnlyList<INode> nodes)
		{
			if (nodes.Count != 6) throw new ArgumentException(
				$"A Shell6 finite element has 6 nodes, but {nodes.Count} nodes were provided.");
			// TODO: Also check the order of the nodes too and perhaps even the shape
		}

		public override IInverseInterpolation3D CreateInverseMappingFor(IReadOnlyList<INode> nodes)
			=> throw new NotImplementedException();

		protected override double[] EvaluateAt(double xi, double eta, double zeta)
		{
			double s1 = xi;
			double s2 = eta;
			double s3 = 1 - xi - eta;
			var shapeFunctions = new double[6];
			shapeFunctions[0] = s1 * (2 * s1 - 1);
			shapeFunctions[1] = s2 * (2 * s2 - 1); ;
			shapeFunctions[2] = s3 * (2 * s3 - 1);
			shapeFunctions[3] = 4 * s1 * s2; 
			shapeFunctions[4] = 4 * s2 * s3;
			shapeFunctions[5] = 4 * s3 * s1;
			return shapeFunctions;
		}

		protected override Matrix EvaluateGradientsAt(double xi, double eta, double zeta)
		{
			double s1 = xi;
			double s2 = eta;
			double s3 = 1 - xi - eta;
			var naturalDerivatives = Matrix.CreateZero(6, 2);

			// Derivatives with respect to Xi
			naturalDerivatives[0, 0] = 4 * s1 - 1;
			naturalDerivatives[1, 0] = 0.0;
			naturalDerivatives[2, 0] = -4 * s3 + 1;
			naturalDerivatives[3, 0] = 4 * s2;
			naturalDerivatives[4, 0] = -4 * s2;
			naturalDerivatives[5, 0] = 4 * (s3 - s1);

			// Derivatives with respect to Eta
			naturalDerivatives[0, 1] = 0.0;
			naturalDerivatives[1, 1] = 4 * s2 - 1;
			naturalDerivatives[2, 1] = -4 * s3 + 1;
			naturalDerivatives[3, 1] = 4 * s1;
			naturalDerivatives[4, 1] = 4 * (s3 - s2);
			naturalDerivatives[5, 1] = -4 * s1;

			return naturalDerivatives;
		}
	}
}
