import { Component, type ErrorInfo, type ReactNode } from 'react';
import { WorkstationApp } from '@/app/WorkstationApp';

interface ErrorBoundaryState {
  error: Error | null;
}

class WorkstationErrorBoundary extends Component<{ children: ReactNode }, ErrorBoundaryState> {
  state: ErrorBoundaryState = { error: null };

  static getDerivedStateFromError(error: Error): ErrorBoundaryState {
    return { error };
  }

  componentDidCatch(error: Error, info: ErrorInfo) {
    console.error('AURA Workstation Runtime Error:', error, info);
  }

  render() {
    if (this.state.error) {
      return (
        <div className="flex h-screen w-screen flex-col items-center justify-center bg-[#090B0D] p-6 text-center text-[#F2F4F5]">
          <h1 className="text-lg font-bold text-[#EF5350]">Workstation Recovery Mode</h1>
          <p className="mt-2 max-w-md font-mono text-xs text-[#929BA5]">
            {this.state.error.message}
          </p>
          <button
            type="button"
            onClick={() => window.location.reload()}
            className="mt-4 rounded border border-[#76E34D] bg-[#76E34D]/15 px-4 py-1.5 text-xs text-[#76E34D]"
          >
            Reload Workstation
          </button>
        </div>
      );
    }
    return this.props.children;
  }
}

export default function App() {
  return (
    <WorkstationErrorBoundary>
      <WorkstationApp />
    </WorkstationErrorBoundary>
  );
}
