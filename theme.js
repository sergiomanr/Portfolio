(() => {
    const root = document.documentElement;
    const storageKey = 'portfolio-theme';

    let toggle;

    function updateLabel() {
        if (!toggle) return;
        const nextTheme = root.dataset.theme === 'dark' ? 'light' : 'dark';
        toggle.setAttribute('aria-label', `Switch to ${nextTheme} mode`);
        toggle.querySelector('span').textContent = nextTheme === 'light' ? 'Light mode' : 'Dark mode';
    }

    function applyTheme(theme) {
        root.dataset.theme = theme;
        root.style.colorScheme = theme;
        updateLabel();
        window.dispatchEvent(new Event('themechange'));
    }

    function restoreTheme() {
        try {
            applyTheme(localStorage.getItem(storageKey) === 'light' ? 'light' : 'dark');
        } catch {
            applyTheme(root.dataset.theme === 'light' ? 'light' : 'dark');
        }
    }

    // Restore before the first paint, including direct visits to project pages.
    restoreTheme();

    document.addEventListener('DOMContentLoaded', () => {
        const nav = document.querySelector('nav');
        if (!nav) return;
        nav.classList.add('site-nav');
        toggle = document.createElement('button');
        toggle.className = 'theme-toggle';
        toggle.type = 'button';
        toggle.innerHTML = `
            <svg class="theme-sun" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true">
                <circle cx="12" cy="12" r="4" />
                <path d="M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5" />
            </svg>
            <svg class="theme-moon" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true">
                <path d="M20.5 14A8.5 8.5 0 0 1 10 3.5 8.5 8.5 0 1 0 20.5 14Z" />
            </svg>
            <span></span>`;
        nav.append(toggle);

        toggle.addEventListener('click', () => {
            applyTheme(root.dataset.theme === 'dark' ? 'light' : 'dark');
            try {
                localStorage.setItem(storageKey, root.dataset.theme);
            } catch {
                // Switching also works when the browser blocks storage.
            }
        });

        updateLabel();
    });

    // A cached page may return with a theme selected on a later page.
    window.addEventListener('pageshow', restoreTheme);
    window.addEventListener('storage', event => {
        if (event.key === storageKey || event.key === null) restoreTheme();
    });
})();
