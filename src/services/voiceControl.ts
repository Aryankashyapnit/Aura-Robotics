/**
 * Browser Web Speech API wrapper for voice-controlled AI commands and spoken status feedback.
 * Gracefully degrades when SpeechRecognition or SpeechSynthesis is unavailable.
 */

interface SpeechRecognitionAlternativeLike {
  transcript: string;
}

interface SpeechRecognitionResultLike {
  readonly isFinal: boolean;
  readonly [index: number]: SpeechRecognitionAlternativeLike | undefined;
}

interface SpeechRecognitionEventLike {
  readonly results: ArrayLike<SpeechRecognitionResultLike>;
}

interface SpeechRecognitionLike {
  lang: string;
  interimResults: boolean;
  maxAlternatives: number;
  continuous: boolean;
  onresult: ((ev: SpeechRecognitionEventLike) => void) | null;
  onerror: ((ev: { error?: string }) => void) | null;
  onend: (() => void) | null;
  start: () => void;
  stop: () => void;
}

type SpeechRecognitionCtor = new () => SpeechRecognitionLike;

function getSpeechRecognitionCtor(): SpeechRecognitionCtor | null {
  if (typeof window === 'undefined') return null;
  const win = window as unknown as {
    SpeechRecognition?: SpeechRecognitionCtor;
    webkitSpeechRecognition?: SpeechRecognitionCtor;
  };
  return win.SpeechRecognition ?? win.webkitSpeechRecognition ?? null;
}

export function isSpeechRecognitionSupported(): boolean {
  return getSpeechRecognitionCtor() !== null;
}

export function isSpeechSynthesisSupported(): boolean {
  return typeof window !== 'undefined' && 'speechSynthesis' in window;
}

export function speakStatus(text: string, enabled = true): void {
  if (!enabled || !isSpeechSynthesisSupported() || !text.trim()) return;
  try {
    window.speechSynthesis.cancel();
    const utter = new SpeechSynthesisUtterance(text);
    utter.rate = 1.05;
    utter.pitch = 0.95;
    window.speechSynthesis.speak(utter);
  } catch {
    // Ignore speech synthesis failures in headless/restricted contexts
  }
}

export function startVoiceRecognition(
  onTranscript: (transcript: string) => void,
  onError: (message: string) => void,
  onEnd: () => void,
): (() => void) | null {
  const Ctor = getSpeechRecognitionCtor();
  if (!Ctor) {
    onError('Browser SpeechRecognition API is unavailable in this environment.');
    onEnd();
    return null;
  }

  const rec = new Ctor();
  rec.lang = 'en-US';
  rec.interimResults = false;
  rec.maxAlternatives = 1;
  rec.continuous = false;

  rec.onresult = (ev) => {
    const lastIdx = ev.results.length - 1;
    const item = ev.results[lastIdx]?.[0]?.transcript?.trim();
    if (item) onTranscript(item);
  };
  rec.onerror = (ev) => {
    onError(ev.error ? `Speech error: ${ev.error}` : 'Voice recognition failed.');
  };
  rec.onend = onEnd;

  try {
    rec.start();
  } catch {
    onError('Unable to start microphone capture.');
    onEnd();
    return null;
  }

  return () => {
    try {
      rec.stop();
    } catch {
      // ignore
    }
  };
}
