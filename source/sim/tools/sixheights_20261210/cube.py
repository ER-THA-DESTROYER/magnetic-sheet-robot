import numpy as np
Br=1.45; a=19.05/2
def bz_axis(z):
    ab=a*a
    f=lambda u: np.arctan(ab/(u*np.sqrt(2*ab+u*u)))
    return Br/np.pi*(f(z-a)-f(z+a))*1000
def bx_side(z,n=400):
    # magnetization along x; charges sigma=+-Br/mu0 on faces x=+-a; B = mu0/(4pi) * sum sigma dA r/|r|^3
    s=(np.arange(n)+.5)/n*2*a-a; Y,Z=np.meshgrid(s,s); dA=(2*a/n)**2
    B=0
    for xs,sg in ((a,1),(-a,-1)):
        rx=0-xs; ry=-Y; rz=z-Z; r3=(rx*rx+ry*ry+rz*rz)**1.5
        B+=sg*np.sum(rx/r3)*dA
    return Br/(4*np.pi)*B*1000
def dip(z):
    m=Br*(2*a)**3/ (4*np.pi)  # mu0 m/(4pi) in T*mm^3
    return 2*m/z**3*1000, m/z**3*1000
for z in [21.3,29.3,37.3,45.3,53.3,61.3]:
    print(z, round(bz_axis(z),1), round(bx_side(z),1), [round(v,1) for v in dip(z)])
