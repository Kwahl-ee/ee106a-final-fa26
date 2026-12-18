/**
 * PDF viewer with zoom, scrolling and download. pdf.js (about 1 MB) is loaded
 * only when this component is first opened, never with the home page.
 */
import { useEffect, useRef, useState } from 'react';
import { Download, Maximize2, Minus, Plus } from 'lucide-react';
import { assetUrl } from '../../content';

type PdfDoc = import('pdfjs-dist').PDFDocumentProxy;

async function loadPdfJs() {
  const pdfjs = await import('pdfjs-dist');
  const worker = await import('pdfjs-dist/build/pdf.worker.min.mjs?url');
  pdfjs.GlobalWorkerOptions.workerSrc = worker.default;
  return pdfjs;
}

const ZOOMS = [0.5, 0.67, 0.8, 1, 1.25, 1.5, 2, 3];

export default function PdfViewer({ src, title }: { src: string; title: string }) {
  const url = assetUrl(src);
  const [doc, setDoc] = useState<PdfDoc | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [zoom, setZoom] = useState<number | 'fit'>('fit');
  const [fitScale, setFitScale] = useState(1);
  const scrollRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    let cancelled = false;
    let loaded: PdfDoc | null = null;
    loadPdfJs()
      .then((pdfjs) => pdfjs.getDocument(url).promise)
      .then((d) => {
        loaded = d;
        if (!cancelled) setDoc(d);
      })
      .catch((e: unknown) => !cancelled && setError(e instanceof Error ? e.message : 'Could not open the PDF.'));
    return () => {
      cancelled = true;
      void loaded?.destroy();
    };
  }, [url]);

  // "Fit" scales the first page to the viewer's width.
  useEffect(() => {
    if (!doc || !scrollRef.current) return;
    const el = scrollRef.current;
    const update = async () => {
      const page = await doc.getPage(1);
      const w = page.getViewport({ scale: 1 }).width;
      setFitScale(Math.max(0.3, (el.clientWidth - 48) / w));
    };
    void update();
    const ro = new ResizeObserver(() => void update());
    ro.observe(el);
    return () => ro.disconnect();
  }, [doc]);

  const scale = zoom === 'fit' ? fitScale : zoom;
  const step = (dir: 1 | -1) => {
    const current = zoom === 'fit' ? fitScale : zoom;
    const next = dir > 0 ? ZOOMS.find((z) => z > current + 0.01) : [...ZOOMS].reverse().find((z) => z < current - 0.01);
    if (next) setZoom(next);
  };

  return (
    <div className="pdf">
      <div className="pdf__toolbar" role="toolbar" aria-label="PDF controls">
        <button type="button" className="icon-btn" onClick={() => step(-1)} aria-label="Zoom out">
          <Minus size={16} />
        </button>
        <span className="mono pdf__zoom" aria-live="polite">
          {Math.round(scale * 100)}%
        </span>
        <button type="button" className="icon-btn" onClick={() => step(1)} aria-label="Zoom in">
          <Plus size={16} />
        </button>
        <button type="button" className="btn btn--ghost btn--sm" onClick={() => setZoom('fit')} aria-pressed={zoom === 'fit'}>
          <Maximize2 size={14} /> Fit width
        </button>
        <span className="pdf__spacer" />
        {doc && <span className="mono pdf__pages">{doc.numPages} page{doc.numPages > 1 ? 's' : ''}</span>}
        <a className="btn btn--sm" href={url} download onClick={(e) => e.stopPropagation()}>
          <Download size={14} /> Download
        </a>
      </div>
      <div className="pdf__scroll" ref={scrollRef} tabIndex={0} aria-label={`${title}, scrollable`}>
        {error && <p className="pdf__msg">{error}</p>}
        {!doc && !error && <p className="pdf__msg mono">Loading PDF…</p>}
        {doc && Array.from({ length: doc.numPages }, (_, i) => <PdfPage key={i} doc={doc} number={i + 1} scale={scale} />)}
      </div>
    </div>
  );
}

function PdfPage({ doc, number, scale }: { doc: PdfDoc; number: number; scale: number }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const [size, setSize] = useState<{ w: number; h: number } | null>(null);

  useEffect(() => {
    let task: { cancel: () => void; promise: Promise<void> } | null = null;
    let cancelled = false;
    void doc.getPage(number).then((page) => {
      if (cancelled || !canvasRef.current) return;
      const ratio = window.devicePixelRatio || 1;
      const viewport = page.getViewport({ scale: scale * ratio });
      const canvas = canvasRef.current;
      canvas.width = Math.floor(viewport.width);
      canvas.height = Math.floor(viewport.height);
      setSize({ w: viewport.width / ratio, h: viewport.height / ratio });
      const ctx = canvas.getContext('2d');
      if (!ctx) return;
      task = page.render({ canvasContext: ctx, viewport });
      task.promise.catch(() => undefined);
    });
    return () => {
      cancelled = true;
      task?.cancel();
    };
  }, [doc, number, scale]);

  return (
    <canvas
      ref={canvasRef}
      className="pdf__page"
      style={size ? { width: size.w, height: size.h } : undefined}
      aria-label={`Page ${number}`}
    />
  );
}
