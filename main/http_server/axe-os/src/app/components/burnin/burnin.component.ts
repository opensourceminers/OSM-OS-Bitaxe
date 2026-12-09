import { Component, OnDestroy, OnInit, ViewEncapsulation } from '@angular/core';
import { HttpErrorResponse } from '@angular/common/http';
import { Subject, switchMap, takeUntil, timer, catchError, EMPTY } from 'rxjs';
import { ToastrService } from 'ngx-toastr';
import { SystemApiService } from 'src/app/services/system.service';
import { getHttpErrorMessage } from 'src/app/utils/error-handler';
import { OsmBurninAssessment, OsmBurninCheck, OsmBurninStatus } from 'src/app/generated/models';

// OSM: shop test mode (burn-in), firmware side in main/osm_burnin.c.
// The page is English like the rest of AxeOS; the printable report is German and English.

type Bilingual = { de: string; en: string };

const CHECK_LABELS: Record<OsmBurninCheck['id'], Bilingual> = {
  hashrate: { de: 'Hashrate (gezählt) zur erwarteten', en: 'Hashrate (counted) vs. expected' },
  errors: { de: 'Fehlerrate des Chips', en: 'Chip error rate' },
  chip: { de: 'Chiptemperatur max.', en: 'Chip temperature max.' },
  regulator: { de: 'Spannungsregler max.', en: 'Voltage regulator max.' },
  fan: { de: 'Lüfter (kleinste Drehzahl)', en: 'Fan (lowest speed)' },
  supply: { de: 'Eingangsspannung min. zur Nennspannung', en: 'Input voltage min. vs. nominal' },
  shares: { de: 'Abgelehnte Shares', en: 'Rejected shares' },
  stability: { de: 'Stabilität (Eingriffe der Wächter)', en: 'Stability (guard interventions)' },
};

const RESULT_LABELS: Record<string, Bilingual> = {
  pass: { de: 'Bestanden', en: 'Pass' },
  warning: { de: 'Hinweis', en: 'Warning' },
  fail: { de: 'Nicht bestanden', en: 'Fail' },
  aborted: { de: 'Abgebrochen', en: 'Aborted' },
  interrupted: { de: 'Unterbrochen (Neustart)', en: 'Interrupted (restart)' },
  none: { de: 'Noch keine Werte', en: 'No values yet' },
};

@Component({
  selector: 'app-burnin',
  templateUrl: './burnin.component.html',
  styleUrls: ['./burnin.component.scss'],
  encapsulation: ViewEncapsulation.None, // print styles must reach the layout around the page
  standalone: false
})
export class BurninComponent implements OnInit, OnDestroy {
  public status?: OsmBurninStatus;
  public durations = [10, 30, 60];
  public minutes = 30;
  public busy = false;
  public loadError = '';

  private destroy$ = new Subject<void>();
  private refresh$ = new Subject<void>();

  constructor(
    private systemService: SystemApiService,
    private toastr: ToastrService,
  ) {}

  ngOnInit(): void {
    // every 5 s while the page is open; right away after start/stop
    this.refresh$.pipe(
      switchMap(() => timer(0, 5000)),
      switchMap(() => this.systemService.getOsmBurnin().pipe(
        catchError((err: HttpErrorResponse) => {
          this.loadError = getHttpErrorMessage(err);
          return EMPTY;
        })
      )),
      takeUntil(this.destroy$)
    ).subscribe(status => {
      this.status = status;
      this.loadError = '';
    });
    this.refresh$.next();
  }

  ngOnDestroy(): void {
    this.destroy$.next();
    this.destroy$.complete();
  }

  get running(): boolean {
    return this.status?.state === 'running';
  }

  get live(): OsmBurninAssessment | undefined {
    return this.status?.live;
  }

  get report(): OsmBurninAssessment | undefined {
    return this.status?.report;
  }

  start(): void {
    this.busy = true;
    this.systemService.postOsmBurnin({ action: 'start', minutes: this.minutes }).subscribe({
      next: () => {
        this.busy = false;
        this.toastr.success(`Test started (${this.minutes} min)`);
        this.refresh$.next();
      },
      error: (err: HttpErrorResponse) => {
        this.busy = false;
        this.toastr.error(`Could not start the test. ${getHttpErrorMessage(err)}`);
      }
    });
  }

  stop(): void {
    this.busy = true;
    this.systemService.postOsmBurnin({ action: 'stop' }).subscribe({
      next: () => {
        this.busy = false;
        this.toastr.warning('Test stopped');
        this.refresh$.next();
      },
      error: (err: HttpErrorResponse) => {
        this.busy = false;
        this.toastr.error(`Could not stop the test. ${getHttpErrorMessage(err)}`);
      }
    });
  }

  print(): void {
    window.print();
  }

  download(): void {
    if (!this.report) {
      return;
    }
    const mac = (this.report.device?.mac || 'device').replace(/:/g, '');
    const blob = new Blob([JSON.stringify(this.report, null, 2)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `burnin-${mac}-${this.report.started || 'report'}.json`;
    a.click();
    URL.revokeObjectURL(url);
  }

  // --- formatting ---

  progressPercent(a?: OsmBurninAssessment): number {
    if (!a?.minutes || a.elapsedSeconds === undefined) {
      return 0;
    }
    return Math.min(100, a.elapsedSeconds / (a.minutes * 60) * 100);
  }

  remaining(a?: OsmBurninAssessment): string {
    if (!a?.minutes || a.elapsedSeconds === undefined) {
      return '';
    }
    const s = Math.max(0, a.minutes * 60 - a.elapsedSeconds);
    return `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  }

  // values exist once the warm-up is over (the firmware counts samples after it)
  hasValues(a?: OsmBurninAssessment): boolean {
    return (a?.values?.['samples'] ?? 0) > 0;
  }

  inWarmup(a?: OsmBurninAssessment): boolean {
    return !!a && (a.elapsedSeconds ?? 0) < (this.status?.settleSeconds ?? 180);
  }

  checkLabel(id: OsmBurninCheck['id']): Bilingual {
    return CHECK_LABELS[id] ?? { de: id, en: id };
  }

  resultLabel(result?: string): Bilingual {
    return RESULT_LABELS[result ?? 'none'] ?? { de: result ?? '', en: result ?? '' };
  }

  resultClass(result?: string): string {
    switch (result) {
      case 'pass': return 'burnin-pass';
      case 'warning': return 'burnin-warning';
      case 'fail':
      case 'interrupted':
      case 'aborted': return 'burnin-fail';
      default: return 'text-secondary';
    }
  }

  checkValue(c: OsmBurninCheck, a: OsmBurninAssessment): string {
    const v = a.values ?? {};
    switch (c.id) {
      case 'hashrate': return `${c.value.toFixed(1)} %`;
      case 'errors': return `${c.value.toFixed(2)} %`;
      case 'chip':
      case 'regulator': return `${c.value.toFixed(1)} °C`;
      case 'fan': return `${Math.round(c.value)} rpm`;
      case 'supply': return `${c.value.toFixed(1)} % (${(v['inputVoltageMin'] ?? 0).toFixed(2)} V)`;
      case 'shares': return `${c.value.toFixed(2)} % (${v['sharesRejected'] ?? 0} / ${(v['sharesAccepted'] ?? 0) + (v['sharesRejected'] ?? 0)})`;
      case 'stability': return `${Math.round(c.value)}`;
      default: return `${c.value}`;
    }
  }

  checkLimit(c: OsmBurninCheck): string {
    switch (c.id) {
      case 'hashrate': return `≥ ${c.pass} % (≥ ${c.warning} %)`;
      case 'supply': return `≥ ${c.pass} % (≥ ${c.warning} %)`;
      case 'errors':
      case 'shares': return `≤ ${c.pass} % (≤ ${c.warning} %)`;
      case 'chip':
      case 'regulator': return `≤ ${c.pass} °C (≤ ${c.warning} °C)`;
      case 'fan': return '> 0 rpm';
      case 'stability': return '0';
      default: return '';
    }
  }

  hashrate(gh?: number): string {
    if (gh === undefined) {
      return '–';
    }
    return gh >= 1000 ? `${(gh / 1000).toFixed(2)} TH/s` : `${gh.toFixed(0)} GH/s`;
  }

  number(v: number | undefined, digits: number, unit: string): string {
    return v === undefined ? '–' : `${v.toFixed(digits)} ${unit}`;
  }

  dateTime(unixSeconds?: number): string {
    if (!unixSeconds) {
      return '–';
    }
    return new Date(unixSeconds * 1000).toLocaleString();
  }

  duration(seconds?: number): string {
    if (!seconds) {
      return '–';
    }
    return `${Math.round(seconds / 60)} min`;
  }
}
