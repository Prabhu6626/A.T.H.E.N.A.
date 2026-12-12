"""Task vocabulary. A stage advances only after its completion predicate holds."""
import math

from .common import fingers


PICK = [('head',[-.53,1.05]),('hand',('right','open')),('observe',None),
        ('reach','approach'),('touch',None),('close_carrier',None),
        ('latch',True),('reach','lift'),('verify_lift',None),('carry',None)]
PLACE = [('reach','above_drop'),('reach','drop'),('release_at_site',None),
         ('hand',('right','open')),('reach','retreat'),('rest','right'),
         ('head',[-.53,1.05]),('verify',None)]
ROUTES = {
    'pickup':[('nav','pickup')]+PICK+[('drop_site','local')]+PLACE,
    'deliver':[('nav','pickup')]+PICK+[('nav','delivery'),('drop_site','delivery')]+PLACE,
    'assist':[('nav','pickup')]+PICK+[('nav','delivery'),('drop_site','delivery')]+PLACE+[('nav','home')],
    'patrol':[('nav',p) for p in ('pickup','delivery','corridor','storage','origin')],
    'home':[('nav','home')], 'follow':[('head',[0.,.22]),('follow',None)],
    'pick':[('nav','pickup')]+PICK, 'place':[('drop_site','local')]+PLACE,
}
ALIASES = {'stand up':'stand','walk forward':'walk','turn left':'left','turn right':'right',
           'move your left arm':'arm left ready','open your right hand':'hand right open',
           'pick up the object':'pick','place the object on the table':'place',
           'go to the workstation':'go pickup','return to home':'home','release':'hand right release',
           'grasp':'grasp right','safe shutdown':'shutdown'}


def decode(text, inventory, positions):
    text = text.strip().lower().rstrip('.')
    parts = ALIASES.get(text,text).split()
    if not parts:
        raise ValueError('empty command')
    op,*args = parts
    if not args and op in ROUTES:
        return list(ROUTES[op])
    if op=='go' and len(args)==1:
        return [('nav',args[0])]
    if op=='head' and len(args)==2:
        return [('head',list(map(float,args)))]
    if op=='hand' and len(args)==2 and args[0] in ('left','right'):
        fingers(args[1])
        return ([('latch',False)] if args==['right','release'] else [])+[('hand',tuple(args))]
    if op=='grasp' and args==['right']:
        return [('close_carrier',None),('latch',True)]
    if op=='arm' and len(args)==2 and args[0] in ('left','right','both') and args[1] in ('home','ready'):
        return [('rest' if args[1]=='home' else 'ready',args[0])]
    if op=='reach' and len(args)==4 and args[0] in ('left','right'):
        v = [float(i) for i in args[1:]]
        if not all(map(math.isfinite,v)):
            raise ValueError('nonfinite target')
        return [('cartesian',(args[0],v))]
    if op=='joint' and len(args)==2:
        n = args[0]
        for g,joints in inventory.items():
            if n in joints and g!='legs':
                v = float(args[1])
                if not joints[n][0]<=v<=joints[n][1]:
                    raise ValueError('joint limit')
                return [('joint',(g,n,v))]
    if op=='stride' and len(args)==3:
        v,w,t = map(float,args)
        if abs(v)<=.045 and abs(w)<=.095 and .2<=t<=60:
            return [('stride',(v,w,t))]
    raise ValueError('unknown command or argument')
