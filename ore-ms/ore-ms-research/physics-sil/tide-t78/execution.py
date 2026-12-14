"""T78 crossing policy and terminal checkpoint publication."""
from dataclasses import asdict
from pathlib import Path
import math
import sys
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for folder in ("tide-t75d", "tide-t75e"):
    sys.path.insert(0, str(ROOT/folder))

from guards import GIB, TOL, Abort, NativeGuard, require, sha, weighted
from launch import persist_json
from native import Native
from publication import Publication
from witness import witnessed

SEEDS = (686010335, 712262196, 474896743)
REFERENCE = 2.201621443856313
COLUMNS = ("K", "half_variance", "injection", "dissipation", "production", "diffusion",
           "divergence", "keta", "keta_b", "low_energy", "added_energy")


class Native78(Native):
    """Use the unchanged publisher initialization with the pinned T78 design."""

    def __init__(self, source, guard, pins):
        require(not any(name.split(".")[0] in {"solver", "physics_ext"} for name in sys.modules),
                "publisher modules were already loaded")
        sys.dont_write_bytecode = True
        sys.path.insert(0, str(source.resolve()))
        import numpy as np
        import torch
        from physics_ext.config_ext import load_ext_config
        from physics_ext.diagnostics_ext import buoyancy_flux, scalar_dissipation, scalar_variance
        from physics_ext.scalar import ScalarTransport
        from solver.diagnostics import spectral_summary
        from solver.solver import build_solver

        design = HERE/"solver-design.yaml"
        require(sha(design)==pins["tide-t78/solver-design.yaml"], "frozen T78 design hash")
        cfg, rot, scalar, strat = load_ext_config(design)
        require((cfg.seed,cfg.solver.forcing.ou_seed,scalar.seed)==SEEDS, "frozen T78 seeds")
        require(cfg.solver.N==256 and cfg.solver.dtype=="fp64" and cfg.solver.device=="cuda"
                and cfg.solver.nu==scalar.kappa==.0024 and scalar.enabled, "frozen solver")
        require(torch.__version__=="2.7.1+cu128" and torch.cuda.device_count()==1
                and torch.cuda.mem_get_info()[0]>=18*GIB, "pinned CUDA preflight")
        torch.cuda.set_per_process_memory_fraction(.55)
        torch.use_deterministic_algorithms(True,warn_only=True)
        self.solver = build_solver(cfg)
        self.grid = grid = self.solver.grid
        self.shape = (256,)*3
        torch.manual_seed(scalar.seed)
        initial = torch.fft.rfftn(torch.randn(self.shape,dtype=grid.rdtype,device=grid.device),
                                  dim=(-3,-2,-1)).unsqueeze(0)
        initial *= scalar.b_rms
        self.scalar = ScalarTransport(grid,scalar,initial)
        self.work = torch.empty((3,*self.shape),dtype=grid.rdtype,device=grid.device)
        self.config = dict(velocity=asdict(cfg.solver),scalar=asdict(scalar))
        self.torch,self.guard,self.scalar_cfg = torch,guard,scalar
        self.variance,self.diffusion,self.flux = scalar_variance,scalar_dissipation,buoyancy_flux
        self.spectral_summary = spectral_summary
        self.spectrum_stride,self.spectrum,self.spectrum_count = cfg.spectrum_every_steps,np.zeros(128),0
        self.pressure_config = rot,scalar,strat
        self.block_spectra = np.zeros((6,128))
        self.block_counts = np.zeros(6,dtype=int)
        self.pins = pins

    def step(self):
        previous = self.spectrum.copy()
        n = self.spectrum_count
        row,reference = super().step()
        if self.spectrum_count > n:
            block = 0 if self.guard.t0 is None else min(
                5,int((row.t-self.guard.t0)/(10*self.guard.turnover)))
            self.block_spectra[block] += self.spectrum-previous
            self.block_counts[block] += 1
        return row,reference

    def state_at_step(self,n):
        return super().state_at_step(n) | dict(t78_block_spectrum_sum=self.block_spectra.tolist(),
                                              t78_block_spectrum_counts=self.block_counts.tolist())

    def pressure(self):
        from experiments.phase_ext.eval_dynamics_ext import _d4_residual
        poisson,gradient = _d4_residual(self.solver.u_hat,self.grid,*self.pressure_config)
        require(all(math.isfinite(v) and 0<=v<=1e-8 for v in (poisson,gradient)), "D4 pressure witness")
        return dict(poisson=poisson,gradient=gradient)

    def witness(self,row):
        return dict(**witnessed(self.state_at_step(row.number),row),pressure=self.pressure())


class Guard(NativeGuard):
    """Change only admission at the first crossing; retain native sampling guards."""

    def __init__(self):
        super().__init__()
        self.crossing = None
        self.rejection = None

    def observe(self,row,elapsed,seconds_left,reference=None):
        if self.crossing is not None or row.t<60:
            require(self.rejection is None,"sampling after rejected crossing")
            return super().observe(row,elapsed,seconds_left,reference)
        previous = self.rows[-1].t if self.rows else 0.
        require(previous<60<=row.t and row.number==len(self.rows)+1 and
                all(math.isfinite(v) for v in (*row.values(),row.t,row.dt,elapsed,seconds_left)) and
                0<row.dt<=.005+TOL and abs(row.t-previous-row.dt)<=TOL, "terminal native clock or diagnostics")
        require(0<=row.divergence<=1e-12 and min(row.kinetic,row.half_variance,row.dissipation,
                row.diffusion,row.keta,row.keta_b,row.low_energy,row.added_energy)>=0,
                "terminal numerical diagnostics")
        require(0<=elapsed<=14_400 and row.number<=30_000 and seconds_left>=10_800,
                "spin-up or preservation budget")
        self.crossing = row
        # A valid terminal state must survive an inadmissible sampling reference
        # or first frame. Record the rejection beside the presampling seal.
        if reference is None:
            self.rejection = "missing velocity reference"
        else:
            length,speed,spectrum = reference
            if (not all(math.isfinite(v) and v>0 for v in (length,speed)) or len(spectrum)!=128
                    or not all(math.isfinite(v) and v>=0 for v in spectrum)):
                self.rejection = "invalid velocity reference"
            elif not 1.5<=length/speed<=3:
                self.rejection = "turnover outside admission range"
            elif min(row.keta,row.keta_b)<1.5:
                self.rejection = "initial scalar opportunity under-resolved"
            if all(math.isfinite(v) and v>0 for v in (length,speed)) and len(spectrum)==128 and all(
                    math.isfinite(v) and v>=0 for v in spectrum):
                self.reference = dict(t=row.t,step=row.number,L_int=length,u_rms=speed,
                                      turnover=length/speed,E=list(spectrum))
        if self.rejection is not None:
            self.rows.append(row)
            return None
        self.t0,self.turnover = row.t,self.reference["turnover"]
        return super().observe(row,elapsed,seconds_left)


def equilibration(guard):
    """Physical diagnostics after the verified crossing checkpoint."""
    windows = [(a,a+5) for a in range(40,60,5)]
    ref = guard.reference["turnover"] if guard.reference else None
    blocks = [weighted(guard.rows,a,b) for a,b in windows]
    overall = weighted(guard.rows,40,60)
    signature = []
    for a,b in windows:
        terms = {}
        for label,p,q in (("kinetic","injection","dissipation"),("half_variance","production","diffusion")):
            running = 0.
            pos = neg = 0.
            signs = []
            for row in guard.rows:
                overlap = min(row.t,b)-max(row.t-row.dt,a)
                if overlap<=0:
                    continue
                net = getattr(row,p)-getattr(row,q)
                running += net*overlap
                sign = (net>0)-(net<0)
                if signs and signs[-1][0]==sign:
                    signs[-1][1] += overlap
                else:
                    signs.append([sign,overlap])
                if sign>0:
                    pos += overlap
                else:
                    neg += overlap if sign<0 else 0
            terms[label] = dict(integrated_net=running,positive_duration=pos,negative_duration=neg,
                                longest_positive=max((t for s,t in signs if s>0),default=0.),
                                longest_negative=max((t for s,t in signs if s<0),default=0.))
        signature.append(terms)
    cumulative = dict(kinetic=[],half_variance=[])
    for name in cumulative:
        net=0.
        for block in signature:
            net+=block[name]["integrated_net"]
            cumulative[name].append(net)
    interpretation = {}
    for i,name in enumerate(cumulative):
        change = [right[i]-left[i] for left,right in zip(blocks,blocks[1:])]
        net = [block[name]["integrated_net"] for block in signature]
        evolving = any(all(sign*v>0 for v in change) and all(sign*v>0 for v in net)
                       for sign in (-1,1))
        reversing = min(net)<0<max(net) and min(change)<0<max(change)
        interpretation[name] = dict(
            adjacent_mean_changes=change,block_net=net,
            observation=("persistent shift with same-sign source–sink imbalance" if evolving else
                         "block mean and net budget reversals" if reversing else "unresolved"))
    return dict(windows=windows,realized_turnover_windows=[(a/ref,b/ref) for a,b in windows] if ref else None,
                common_reference_age=guard.crossing.t/REFERENCE,
                realized_age=guard.crossing.t/ref if ref else None,columns=COLUMNS,
                block_means=blocks,window_mean=overall,signed_budgets=signature,cumulative_net=cumulative,
                old_block_deviation_percent=[[100*(row[i]/overall[i]-1) if overall[i]>0 else None
                                              for i in (0,1)] for row in blocks],
                early_to_late_mean_change={name:(blocks[2][i]+blocks[3][i]-blocks[0][i]-blocks[1][i])/2
                                           for i,name in enumerate(COLUMNS[:2])},
                interpretation=interpretation,
                caveat="A fixed-age crossing and closed budgets do not establish equilibrium.",
                role="physical diagnostics; no statistical admission decision")


def package_journal(root,through,scratch,name):
    members=[root/f"step{n:04}.json" for n in range(1,through+1)]
    scratch.before_write(sum(p.stat().st_size+2048 for p in members)+1_048_576)
    target=root/name
    with tarfile.open(target,"x:gz") as out:
        for path in members:
            out.add(path,arcname=path.name,recursive=False)
    return target


class TerminalPublication(Publication):
    """Publish the crossing once and make it durable before Layer B is evaluated."""

    def __init__(self,root,scratch,state_at_step,scalar_at_step,guard,witness,preserve,provenance):
        self.witness,self.preserve,self.provenance = witness,preserve,provenance
        self.witnesses = {}
        self.terminal_seal = None
        self.pending_witness = None
        self.wrap_state = state_at_step
        super().__init__(root,scratch,self.state,scalar_at_step,guard)

    def state(self,n):
        require(self.pending_witness and self.pending_witness["step"]==n,"checkpoint witness association")
        return self.wrap_state(n) | {"t78_provenance":self.provenance,"t78_witness":self.pending_witness}

    def persist(self,row,event):
        crossing = row is self.guard.crossing
        if crossing or (event and event["checkpoint"]):
            witness = self.witness(row)
            witness_name=f"witness{row.number:06}.json"
            self.pending_witness = dict(step=row.number,t=row.t,values=witness)
            persist_json(self.root/witness_name,self.pending_witness)
            if event:
                self.witnesses[event["index"]] = witness
        receipt = super().persist(row,event)
        if not crossing:
            return receipt
        if event is None:
            self.scratch.before_write(1_000_000_000)
            state = self.state(row.number) | dict(step=row.number,t=row.t,dt=row.dt,cursor=self.cursor.copy(),
                diagnostic_sha256=self.export.ledger_digest(self.root,row.number),
                t78_stage="PRE_SAMPLING_REJECTION",t78_rejection=self.guard.rejection)
            require({"u_hat","theta_hat","ou_hat","ou_rng","torch_rng","cuda_rng","numpy_rng","python_rng",
                     "controller","config","ou_freeze","last_umax","last_eps_inj","schedule"}<=state.keys(),
                    "incomplete terminal state")
            saved = self.export.checkpoint(self.root,state)
            require(saved.stat().st_size<=1_000_000_000,"terminal checkpoint size")
            self.latest = saved,sha(saved)
        path,digest = self.latest
        require(path.with_suffix(".sha256").read_text().strip()==digest,"terminal checkpoint seal")
        marker = self.root/"t0-receipt.json"
        persist_json(marker,dict(checkpoint=path.name,sha256=digest,step=row.number,t=row.t,
                     cursor=self.cursor.copy(),stage="J0" if event else "PRE_SAMPLING_REJECTION",
                     rejection=self.guard.rejection,witness=witness_name))
        journal = package_journal(self.root,row.number,self.scratch,"spinup-journal.tar.gz")
        names = [path.name,path.with_suffix(".sha256").name,marker.name,journal.name,witness_name]
        if event:
            names.append("frame0000.pt")
        verified = self.preserve(names)
        require(set(verified)==set(names) and verified[path.name]==digest and
                all(sha(self.root/name)==verified[name] for name in names if name!=path.name),
                "incomplete or mismatched durable t0 read-back")
        self.terminal_seal = dict(sha256=digest,files=verified,stage="J0" if event else "PRE_SAMPLING_REJECTION")
        persist_json(self.root/"t0-durable.json",self.terminal_seal)
        persist_json(self.root/"equilibration.json",equilibration(self.guard))
        if event is None:
            raise Abort(self.guard.rejection)
        return receipt
