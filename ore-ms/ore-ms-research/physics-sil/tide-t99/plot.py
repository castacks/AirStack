"""Plot pilot path support and controlled atmospheric transmission."""
import json

import matplotlib.pyplot as plt
import numpy as np

from feasibility import HERE


def main():
    data=json.loads((HERE/"results.json").read_text())
    fig,(a,b)=plt.subplots(1,2,figsize=(8,3.1),layout="constrained")
    x=np.arange(len(data["subset"]))
    for i,(mode,color) in enumerate((("rgb","#45728e"),("thr","#a45132"))):
        support=[item["modes"][mode]["supported_slant"]/item["modes"][mode]["raster_pixels"]
                 for item in data["subset"]]
        a.bar(x+(.2 if i else -.2),support,.38,label=("RGB","LWIR")[i],color=color)
    a.set(xticks=x,xticklabels=[row["stem"] for row in data["subset"]],
          ylabel="Fraction of source raster",title="Valid 1–30 m slant paths",ylim=(0,.6))
    a.legend(frameon=False)
    distance=np.arange(1,31)
    for i,tx in enumerate(np.array(data["witness_transmission"])):
        b.plot(distance,tx[:,0],label=f'{data["subset"][i]["elapsed_s"]:.3f} s')
    b.set(xlabel="Slant path (m), center ray",ylabel="Red-band transmission",
          title="Controlled T87 transport")
    b.legend(frameon=False)
    fig.savefig(HERE/"path-feasibility.png",dpi=160)


if __name__=="__main__":
    main()
