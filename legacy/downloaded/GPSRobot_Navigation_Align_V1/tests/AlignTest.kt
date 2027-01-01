package com.example.gpsrobot
import kotlin.math.*
fun main() {
    val o=NavigationAlign.Point(18.7,105.7)
    fun p(x:Double,y:Double)=NavigationAlign.Point(o.lat+y/111195.08,o.lon+x/(111195.08*cos(o.lat*PI/180)))
    fun run(r:List<NavigationAlign.Point>,pos:NavigationAlign.Point?,h:Double?)=NavigationAlign.compute(r,pos,h)
    fun near(a:Double?,b:Double,tol:Double=0.1){check(a!=null && abs(a-b)<tol){"$a vs $b"}}
    val east=listOf(o,p(30.0,0.0)); val north=listOf(o,p(0.0,30.0))
    near(run(east,o,35.0).turn,55.0); near(run(north,o,350.0).turn,10.0)
    near(run(north,o,10.0).turn,-10.0); near(run(east,o,270.0).turn,180.0)
    val right=listOf(o,p(0.0,20.0),p(20.0,20.0))
    near(run(right,p(0.0,10.0),0.0).bearing,0.0)
    near(run(right,p(0.0,18.0),0.0).bearing,56.31,0.2)
    near(run(right,p(5.0,20.0),90.0).turn,0.0)
    check(run(east,p(0.0,20.0),0.0).state=="OFF_ROUTE")
    check(run(east,p(29.0,0.0),90.0).state=="NEAR_END")
    check(run(east,o,null).state=="NO_HEADING")
    check(run(east,null,0.0).state=="NO_POSITION")
    check(run(emptyList(),o,0.0).state=="NO_ROUTE")
    check(run(listOf(o,o),o,0.0).state=="INVALID_ROUTE")
    check(run(listOf(p(-20.0,0.0),p(20.0,0.0),p(20.0,20.0),p(0.0,20.0),p(0.0,-20.0)),o,0.0).state=="AMBIGUOUS")
    check(run(listOf(o,o,p(30.0,0.0)),o,90.0).state=="OK")
    println("PASS: 14 cases (directions, wrap, corner, missing data, end, off-route, crossing, duplicates)")
}
