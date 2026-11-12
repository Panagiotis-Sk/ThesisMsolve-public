using Accord.Math.Random;
using Accord.Statistics.Distributions;
using Accord.Statistics.Distributions.Multivariate;
using Accord.Statistics.Distributions.Univariate;
using MGroup.Stochastic.Interfaces;
using System;
using System.Linq;

namespace MGroup.Stochastic
{
	public class MetropolisHastings : IMarkovChainMonteCarloSampler
	{
		Func<double[], double> model;
		MultivariateNormalDistribution proposalDistribution;

		public double[] initialSample;
		private double[] currentSample;
		private double[] candidateSample;

		private int burnIn;
		private int rejectionRate;
		private int numModelParameters;
		private Random randomSource;
		private int totalDimensions;

		public MetropolisHastings(int numModelParameters, Func<double[], double> model, MultivariateNormalDistribution proposal, int burnIn = 0, int rejectionRate = 0)
		{
			this.model = model;
			this.proposalDistribution = proposal;
			this.burnIn = burnIn;
			this.rejectionRate = rejectionRate;
			this.numModelParameters = numModelParameters;
			this.totalDimensions = proposal.Dimension;
			this.currentSample = new double[totalDimensions];
			this.candidateSample = new double[totalDimensions];
			this.randomSource = Generator.Random;
		}

		/// <summary>
		/// Fraction of accepted proposals in the last call of GenerateSamples (burn-in included).
		/// </summary>
		public double AcceptanceRate { get; private set; }

		/// <summary>
		/// Random-walk Metropolis-Hastings. Runs exactly numSamples + burnIn iterations (one model evaluation each,
		/// plus one for the starting point) and stores the current sample at every iteration after the burn-in,
		/// also when the candidate is rejected.
		/// </summary>
		public double[,] GenerateSamples(int numSamples)
		{
			var samples = new double[numSamples, totalDimensions];
			var covariance = proposalDistribution.Covariance;

			// Starting point: initialSample if given, otherwise the mean of the proposal
			currentSample = (initialSample ?? proposalDistribution.Mean).ToArray();
			var currentEvaluation = model(currentSample.Take(numModelParameters).ToArray());
			var accepted = 0;

			for (int iteration = 0; iteration < numSamples + burnIn; iteration++)
			{
				// Random-walk proposal centred at the current sample
				candidateSample = new MultivariateNormalDistribution(currentSample, covariance).Generate();
				var candidateEvaluation = model(candidateSample.Take(numModelParameters).ToArray());

				// Acceptance criterion in log form: log(u) < log(posterior ratio)
				if (Math.Log(randomSource.NextDouble()) < candidateEvaluation - currentEvaluation)
				{
					currentSample = candidateSample;
					currentEvaluation = candidateEvaluation;
					accepted++;
				}

				// The current sample is stored at every iteration, also when the candidate is rejected
				if (iteration >= burnIn)
				{
					for (int i = 0; i < totalDimensions; i++)
					{
						samples[iteration - burnIn, i] = currentSample[i];
					}
				}
			}

			AcceptanceRate = (double)accepted / (numSamples + burnIn);
			return samples;
		}
	}
}
