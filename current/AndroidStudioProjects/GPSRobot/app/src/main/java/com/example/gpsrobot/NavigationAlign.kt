package com.example.gpsrobot

import kotlin.math.*

/** Diagnostic only. No motor commands, no ROS or Firebase writes. */
object NavigationAlign {
    data class Point(val lat: Double, val lon: Double)
    data class Result(val state: String, val bearing: Double? = null,
                      val turn: Double? = null, val crossTrack: Double? = null,
                      val remaining: Double? = null)
    private data class XY(val x: Double, val y: Double) {
        operator fun minus(o: XY) = XY(x-o.x, y-o.y)
        operator fun plus(o: XY) = XY(x+o.x, y+o.y)
        operator fun times(k: Double) = XY(x*k,y*k)
        fun dot(o: XY) = x*o.x+y*o.y
        fun norm() = hypot(x,y)
    }
    private data class Segment(val a: XY, val b: XY, val s: Double, val length: Double)
    private data class Projection(val s: Double, val distance: Double)
    private fun valid(p: Point) = p.lat.isFinite() && p.lon.isFinite() && p.lat in -85.0..85.0 && p.lon in -180.0..180.0
    fun wrap360(x: Double) = ((x % 360.0) + 360.0) % 360.0
    // Clockwise positive; at exactly 180 degrees choose right.
    fun signedTurn(target: Double, current: Double): Double {
        val d = wrap360(target-current)
        return if (d > 180.0) d-360.0 else d
    }
    fun compute(route: List<Point>, position: Point?, heading: Double?): Result {
        if (route.size < 2) return Result("NO_ROUTE")
        if (position == null || !valid(position)) return Result("NO_POSITION")
        if (route.any { !valid(it) }) return Result("INVALID_ROUTE")
        val rad = PI/180.0
        val scale = 6371008.8*rad
        val east = scale*cos(position.lat*rad)
        val pts = route.map { XY((wrap360(it.lon-position.lon+180.0)-180.0)*east, (it.lat-position.lat)*scale) }
        // Local planar projection is for local road geometry, not global geodesics.
        var total = 0.0
        val segs = ArrayList<Segment>()
        for (i in 0 until pts.lastIndex) {
            val a=pts[i]; val b=pts[i+1]; val len=(b-a).norm()
            if (len < 0.001) continue
            segs.add(Segment(a,b,total,len)); total += len
        }
        if (segs.isEmpty()) return Result("INVALID_ROUTE")
        val projections = segs.map { g ->
            val d=g.b-g.a
            val t=(-g.a.dot(d)/(g.length*g.length)).coerceIn(0.0,1.0)
            Projection(g.s+t*g.length,(g.a+d*t).norm())
        }
        val best=projections.minByOrNull { it.distance }!!
        val remaining=(total-best.s).coerceAtLeast(0.0)
        if (best.distance > 15.0) return Result("OFF_ROUTE", crossTrack=best.distance, remaining=remaining)
        // A crossing or closely parallel return can have two equally plausible positions.
        if (projections.any { abs(it.s-best.s)>12.0 && it.distance<=best.distance+2.0 })
            return Result("AMBIGUOUS",crossTrack=best.distance,remaining=remaining)
        if (remaining<=3.0 && pts.last().norm()<=3.0)
            return Result("NEAR_END",crossTrack=best.distance,remaining=remaining)
        val goalS=min(total,best.s+5.0)
        val g=segs.firstOrNull { goalS<=it.s+it.length } ?: segs.last()
        val goal=g.a+(g.b-g.a)*((goalS-g.s)/g.length).coerceIn(0.0,1.0)
        if (goal.norm()<0.3) return Result("NO_DIRECTION",crossTrack=best.distance,remaining=remaining)
        val bearing=wrap360(atan2(goal.x,goal.y)/rad)
        if (heading==null || !heading.isFinite() || heading !in 0.0..360.0)
            return Result("NO_HEADING",bearing=bearing,crossTrack=best.distance,remaining=remaining)
        return Result("OK",bearing,signedTurn(bearing,heading),best.distance,remaining)
    }
}
