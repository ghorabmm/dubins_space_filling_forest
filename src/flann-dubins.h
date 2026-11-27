/***********************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright 2008-2009  Marius Muja (mariusm@cs.ubc.ca). All rights reserved.
 * Copyright 2008-2009  David G. Lowe (lowe@cs.ubc.ca). All rights reserved.
 *
 * THE BSD LICENSE
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *************************************************************************/

#pragma once

#include <flann/algorithms/dist.h>
#include <cmath>

// Restore the project-specific metric from commit b709cfa.
// It was lost when the bundled FLANN copy became a submodule.
// Keep its original radius default and distance behavior.
namespace flann {

/**
 * aproximate Dubins funktor
 */
template<class T>
struct L2Dubins
{
	typedef bool is_kdtree_distance;

	typedef T ElementType;
	typedef typename Accumulator<T>::Type ResultType;

	static T radius;

	static inline T normalize_angle_positive(T angle)
			{
		return fmod(fmod(angle, 2.0 * M_PI) + 2.0 * M_PI, 2.0 * M_PI);
	}

	static inline T normalize_angle(T angle)
			{
		double a = normalize_angle_positive(angle);
		if ( a > M_PI )
		a -= 2.0 * M_PI;
		return a;
	}

	static inline T shortest_angular_distance(T from, T to)
			{
		return normalize_angle(to - from);
	}
	/**
	 *  Compute the squared Euclidean distance between two vectors.
	 *
	 *	This is highly optimised, with loop unrolling, as it is one
	 *	of the most expensive inner loops.
	 *
	 *	The computation of squared root at the end is omitted for
	 *	efficiency.
	 */
	template<typename Iterator1, typename Iterator2>
	ResultType operator()(Iterator1 a, Iterator2 b, size_t size, ResultType worst_dist = -1) const
			{
		ResultType result = ResultType();
		ResultType diff0, diff1, diff2;
		Iterator1 last = a + size;
		Iterator1 lastgroup = last - 2;
		//std::cout << radius <<std::endl;
		/* Process 4 items with each loop for efficiency. */
		while ( a < lastgroup ) {
			diff0 = (ResultType) (a[0] - b[0]);
			diff1 = (ResultType) (a[1] - b[1]);
			diff2 = (ResultType) (shortest_angular_distance(a[2], b[2]));

			result += diff0 * diff0 + diff1 * diff1 + radius * radius * diff2 * diff2;
			a += 3;
			b += 3;

			if ( (worst_dist > 0) && (result > worst_dist) ) {
				return result;
			}
		}
		/* Process last 0-3 pixels.  Not needed for standard vector lengths. */
		while ( a < last ) {
			diff0 = (ResultType) (*a++ - *b++);
			result += diff0 * diff0;
		}
		return result;
	}

	/**
	 *	Partial euclidean distance, using just one dimension. This is used by the
	 *	kd-tree when computing partial distances while traversing the tree.
	 *
	 *	Squared root is omitted for efficiency.
	 */
	template<typename U, typename V>
	inline ResultType accum_dist(const U& a, const V& b, int part) const
			{
		if ( part == 2 ) {
			ResultType ang_diff = shortest_angular_distance(a, b);
			return radius * radius * ang_diff * ang_diff;
		} else {
			return (a - b) * (a - b);
		}
	}
};
template<class T>
T L2Dubins<T>::radius = 0;

} // namespace flann
