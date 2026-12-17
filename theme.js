(() => {
    const root = document.documentElement;
    const storageKey = 'portfolio-theme';

    // Apply the saved palette before the stylesheet and video are painted.
    try {
        root.dataset.theme = localStorage.getItem(storageKey) === 'light' ? 'light' : 'dark';
    } catch {
        root.dataset.theme = 'dark';
    }
    root.style.colorScheme = root.dataset.theme;

    document.addEventListener('DOMContentLoaded', () => {
        const toggle = document.querySelector('.theme-toggle');

        function updateLabel() {
            const nextTheme = root.dataset.theme === 'dark' ? 'light' : 'dark';
            toggle.setAttribute('aria-label', `Switch to ${nextTheme} mode`);
            toggle.querySelector('span').textContent = nextTheme === 'light' ? 'Light mode' : 'Dark mode';
        }

        toggle.addEventListener('click', () => {
            root.dataset.theme = root.dataset.theme === 'dark' ? 'light' : 'dark';
            root.style.colorScheme = root.dataset.theme;
            try {
                localStorage.setItem(storageKey, root.dataset.theme);
            } catch {
                // Switching also works when the browser blocks storage.
            }
            updateLabel();
        });

        updateLabel();
    });
})();
