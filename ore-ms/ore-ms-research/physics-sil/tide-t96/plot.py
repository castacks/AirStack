"""Plot T96 performance summaries from the saved machine receipt."""
import json

import matplotlib.pyplot as plt
import numpy as np

from fixture import HERE
from study96 import CONDITIONS,MODES,read


def main():
    report=read(HERE/"results.json")["geometry"]
    rows=[json.loads(line) for line in (HERE/"paired-results.jsonl").read_text().splitlines()]
    fig,axes=plt.subplots(1,3,figsize=(10,3.5),layout="constrained")
    for ax,(field,title,unit) in zip(axes,(
        ("tracked","Tracker-accepted correspondences","Median per pair"),
        ("consistent","Reference-consistent correspondences","Total across 32 pairs"),
        ("translation_direction_deg","Translation direction error","Median degrees"),
    ),strict=True):
        x=np.arange(3)
        for i,(mode,color) in enumerate(zip(MODES,("#416b89","#ae5c38"),strict=True)):
            values=[report[mode][c][field]["median"] for c in CONDITIONS]
            if field=="consistent":
                values=[sum(row["conditions"][c][mode][field] for row in rows) for c in CONDITIONS]
            ax.bar(x+(-.18 if i==0 else .18),values,.34,label=mode,color=color)
        ax.set(xticks=x,xticklabels=("Clear","Fog","Fog +\nocclusion"), title=title,ylabel=unit)
    fig.legend(*axes[0].get_legend_handles_labels(),loc="outside lower center",frameon=False,ncol=2)
    fig.savefig(HERE/"geometry-performance.png",dpi=160)


if __name__=="__main__":
    main()
