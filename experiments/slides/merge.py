s=open('build_v1.js').read();n=open('new.js').read();l=open('lim.js').read()
s=s.replace('accent6:"D0D0D0"','accent6:"6B5FA8"')
a=s.index('// 5\n');b=s.index('// 8\n');s=s[:a]+n+s[b:]
# chart style constants are defined before slide 3's chart, so they are available to the new slides
s=s.replace('(async()=>{',l+open('extra.js').read()+'(async()=>{') if False else s.replace('(async()=>{',open('extra.js').read()+l+'(async()=>{')
open('build.js','w').write(s)
# analysis slides: 1 before the stress test, 2 before the limitations
s=open('build.js').read()
for k,f in (('// stress test\n','ana1.js'),('// limitations\n','ana2.js')):
    assert s.count(k)==1;s=s.replace(k,open(f).read()+k)
open('build.js','w').write(s)
