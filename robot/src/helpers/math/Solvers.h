#ifndef BUCKY_SOLVERS_H
#define BUCKY_SOLVERS_H

#include <cmath>

#include <optimizations/logic.h>
#include <optimizations/optimizations.h>

namespace Solvers
{
	template <typename F, typename DF>
	FORCE_INLINE float newton(float x, const float lo, const float hi, const int iterations, F f, DF slope)
	{
		for (int i = 0; i < iterations; i++)
		{
			x -= f(x) / slope(x);
			x = clamp(x, lo, hi);
		}
		return x;
	}

	// Root of f in [lo, hi]; without a sign change, the end with the smaller |f|.
	template <typename F>
	FORCE_INLINE float bisect(float lo, float hi, const int iterations, F f)
	{
		float fLo = f(lo);
		const float fHi = f(hi);
		if ((fLo > 0.0f) == (fHi > 0.0f)) return fabsf(fLo) <= fabsf(fHi) ? lo : hi;
		for (int i = 0; i < iterations; i++)
		{
			const float mid = 0.5f * (lo + hi);
			const float fMid = f(mid);
			if ((fMid > 0.0f) == (fLo > 0.0f))
			{
				lo = mid;
				fLo = fMid;
			}
			else
			{
				hi = mid;
			}
		}
		return 0.5f * (lo + hi);
	}

	template <typename F>
	FORCE_INLINE float forwardDifference(F f, const float x, const float step, const float f0)
	{
		return (f(x + step) - f0) / step;
	}

	struct NormalEquations2
	{
		float haa = 0.0f, hab = 0.0f, hbb = 0.0f;
		float ga = 0.0f, gb = 0.0f;

		FORCE_INLINE void add(const float da, const float db, const float residual, const float weight)
		{
			haa += weight * da * da;
			hab += weight * da * db;
			hbb += weight * db * db;
			ga += weight * da * residual;
			gb += weight * db * residual;
		}

		FORCE_INLINE bool solve(float& stepA, float& stepB) const
		{
			const float det = haa * hbb - hab * hab;
			if (fabsf(det) < 1e-12f) return false;
			stepA = (hbb * ga - hab * gb) / det;
			stepB = (haa * gb - hab * ga) / det;
			return true;
		}
	};

	struct Observation
	{
		float value;
		float weight;
	};

	template <typename Model, typename StepB, typename Bound>
	FORCE_INLINE void gaussNewton2(float& a, float& b, const int iterations, const Observation* observations,
	                               const int count, Model model, const float stepA, StepB stepB, Bound bound)
	{
		for (int iter = 0; iter < iterations; iter++)
		{
			NormalEquations2 normal;
			const float hB = stepB(b);
			for (int i = 0; i < count; i++)
			{
				const float predicted = model(i, a, b);
				const float da = forwardDifference([&](const float x) { return model(i, x, b); }, a, stepA, predicted);
				const float db = forwardDifference([&](const float x) { return model(i, a, x); }, b, hB, predicted);
				normal.add(da, db, observations[i].value - predicted, observations[i].weight);
			}
			float deltaA, deltaB;
			if (!normal.solve(deltaA, deltaB)) break;
			a += deltaA;
			b += deltaB;
			bound(a, b);
		}
	}

	constexpr int LM_MAX_RESIDUALS = 16;

	struct LMOptions
	{
		int maxIterations = 8;
		int maxTrials = 5;        // damping retries per iteration
		float lambda0 = 0.1f;
		float tolA = 1e-4f;       // stop when both steps are below these
		float tolB = 1e-3f;
	};

	struct LMResult
	{
		float cost = 0.0f;        // sum of squared (whitened) residuals
		NormalEquations2 curvature; // JᵀJ at the solution: its inverse is the covariance
		int iterations = 0;
		int evaluations = 0;      // residual passes, the run-time measure
		bool converged = false;   // step fell below tolerance (false: iteration cap or stalled)
	};

	// Levenberg–Marquardt on two unknowns. residuals(a, b, r) fills r[0..count) with whitened
	// residuals (observed − predicted) / σ. Jacobian by forward differences, Marquardt scaling;
	// a step is only taken when it lowers the cost.
	template <typename Residuals, typename StepB, typename Bound>
	LMResult levenbergMarquardt2(float& a, float& b, const int count, Residuals residuals,
	                             const float stepA, StepB stepB, Bound bound, const LMOptions& opt = {})
	{
		LMResult res;
		const int n = count < LM_MAX_RESIDUALS ? count : LM_MAX_RESIDUALS;
		float r0[LM_MAX_RESIDUALS], ra[LM_MAX_RESIDUALS], rb[LM_MAX_RESIDUALS], rt[LM_MAX_RESIDUALS];
		const auto sumSq = [n](const float* r) {
			float c = 0.0f;
			for (int i = 0; i < n; i++) c += r[i] * r[i];
			return c;
		};
		const auto linearise = [&](NormalEquations2& normal) {
			const float hB = stepB(b);
			residuals(a + stepA, b, ra);
			residuals(a, b + hB, rb);
			res.evaluations += 2;
			normal = {};
			// r = y − f, so the model's slope is ∂f = −∂r and the step solves (JᵀJ) δ = Jᵀ r.
			for (int i = 0; i < n; i++)
				normal.add((r0[i] - ra[i]) / stepA, (r0[i] - rb[i]) / hB, r0[i], 1.0f);
		};

		bound(a, b);
		residuals(a, b, r0);
		res.evaluations = 1;
		float cost = sumSq(r0);
		float lambda = opt.lambda0;

		for (int it = 0; it < opt.maxIterations; it++)
		{
			res.iterations = it + 1;
			NormalEquations2 normal;
			linearise(normal);

			bool accepted = false;
			float stepTakenA = 0.0f, stepTakenB = 0.0f;
			for (int trial = 0; trial < opt.maxTrials; trial++)
			{
				NormalEquations2 damped = normal;
				damped.haa *= 1.0f + lambda;
				damped.hbb *= 1.0f + lambda;
				float dA, dB;
				if (!damped.solve(dA, dB))
				{
					lambda *= 10.0f;
					continue;
				}
				float na = a + dA, nb = b + dB;
				bound(na, nb);
				residuals(na, nb, rt);
				res.evaluations++;
				const float c = sumSq(rt);
				if (c < cost)
				{
					stepTakenA = na - a;
					stepTakenB = nb - b;
					a = na;
					b = nb;
					cost = c;
					for (int i = 0; i < n; i++) r0[i] = rt[i];
					lambda = lambda / 3.0f < 1e-6f ? 1e-6f : lambda / 3.0f;
					accepted = true;
					break;
				}
				lambda *= 3.0f;
			}
			if (!accepted) break;
			if (fabsf(stepTakenA) < opt.tolA && fabsf(stepTakenB) < opt.tolB)
			{
				res.converged = true;
				break;
			}
		}

		linearise(res.curvature);
		res.cost = cost;
		return res;
	}
} // namespace Solvers

#endif //BUCKY_SOLVERS_H
