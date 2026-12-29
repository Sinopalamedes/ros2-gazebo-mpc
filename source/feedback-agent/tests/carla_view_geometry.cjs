// Verify the view rotates geometry and headings together without changing distances.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const html=fs.readFileSync(path.join(__dirname,'../feedback_agent/demo/carla_console.html'),'utf8');
const helper=html.match(/^function routeView\(reference\).*$/m);
assert.ok(helper,'routeView helper is present');
const context=vm.createContext({Math});
vm.runInContext(helper[0],context);
for(const reference of [[[23,-326],[4,-324]],[[0,0],[8,3]],[[0,0],[0,8]]]){
    const original=JSON.stringify(reference),view=context.routeView(reference);
    const start=view.point(reference[0]),goal=view.point(reference[1]);
    assert.ok(goal[0]>start[0],'S is left of G');
    assert.ok(Math.abs(goal[1]-start[1])<1e-10,'route chord is horizontal');
    const distance=Math.hypot(reference[1][0]-reference[0][0],reference[1][1]-reference[0][1]);
    assert.ok(Math.abs(Math.hypot(goal[0]-start[0],goal[1]-start[1])-distance)<1e-10);
    const heading=Math.atan2(reference[1][1]-reference[0][1],reference[1][0]-reference[0][0]);
    assert.ok(Math.abs(view.heading(heading))<1e-10,'vehicle heading follows view rotation');
    assert.equal(JSON.stringify(reference),original);
}
console.log('PASS: west/east/north routes, distance and heading consistency');
